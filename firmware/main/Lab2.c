#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "vl53l0x.h"

static const char *TAG = "TB6612_CONTROL";

// --- PINES DE CONTROL TB6612 ---
#define PIN_STBY        GPIO_NUM_5
#define PIN_PWMA        GPIO_NUM_4
#define PIN_AIN1        GPIO_NUM_6
#define PIN_AIN2        GPIO_NUM_1
#define PIN_PWMB        GPIO_NUM_2
#define PIN_BIN1        GPIO_NUM_3
#define PIN_BIN2        GPIO_NUM_36

// --- ENTRADAS ANALÓGICA E I2C ---
#define POT_ADC_UNIT    ADC_UNIT_1
#define POT_ADC_CHANNEL ADC_CHANNEL_4 // GPIO 20
#define OVERSAMPLE_N    256

#define QWIIC_SDA_PIN   GPIO_NUM_7
#define QWIIC_SCL_PIN   GPIO_NUM_8

static adc_oneshot_unit_handle_t adc_handle = NULL;
static adc_cali_handle_t adc_cali_handle = NULL;
static i2c_master_bus_handle_t bus_handle = NULL;
static vl53l0x_handle_t tof_sensor = NULL;

// --- HISTORIALES PARA EL CONTROLADOR DISCRETO (Motor A - Orden 4) ---
static float u_hist_a[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float e_hist_a[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// --- CONFIGURACIÓN DE PWM (LEDC) ---
static void init_tb6612_pwm(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_STBY) | (1ULL << PIN_AIN1) | (1ULL << PIN_AIN2) |
                        (1ULL << PIN_BIN1) | (1ULL << PIN_BIN2),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io_conf);
    gpio_set_level(PIN_STBY, 1);

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer_cfg);

    ledc_channel_config_t ch_a = {
        .gpio_num = PIN_PWMA,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ledc_channel_config(&ch_a);

    ledc_channel_config_t ch_b = {
        .gpio_num = PIN_PWMB,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ledc_channel_config(&ch_b);
}

// Control Motor A (Ángulo de 6V alimentado a 12V -> Limitado a 512 máx)
static void set_motor_a(int effort) {
    if (effort > 512) effort = 512;
    if (effort < -512) effort = -512;

    if (effort > 0) {
        gpio_set_level(PIN_AIN1, 1);
        gpio_set_level(PIN_AIN2, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, effort);
    } else if (effort < 0) {
        gpio_set_level(PIN_AIN1, 0);
        gpio_set_level(PIN_AIN2, 1);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, -effort);
    } else {
        gpio_set_level(PIN_AIN1, 0);
        gpio_set_level(PIN_AIN2, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    }
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

// Control Motor B (Lineal de 12V -> Rango completo hasta 1023)
static void set_motor_b(int effort) {
    if (effort > 1023) effort = 1023;
    if (effort < -1023) effort = -1023;
    if (effort > 0) {
        gpio_set_level(PIN_BIN1, 1);
        gpio_set_level(PIN_BIN2, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, effort);
    } else if (effort < 0) {
        gpio_set_level(PIN_BIN1, 0);
        gpio_set_level(PIN_BIN2, 1);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, -effort);
    } else {
        gpio_set_level(PIN_BIN1, 0);
        gpio_set_level(PIN_BIN2, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
    }
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

// --- INICIALIZACIÓN DE PERIFÉRICOS ---
static void init_peripherals(void) {
    // Configurar la entrada estándar (stdin) como no bloqueante para comandos de MATLAB
    int flags = fcntl(0, F_GETFL, 0);
    fcntl(0, F_SETFL, flags | O_NONBLOCK);

    // ADC para el potenciómetro
    adc_oneshot_unit_init_cfg_t init_config = {.unit_id = POT_ADC_UNIT};
    if (adc_oneshot_new_unit(&init_config, &adc_handle) == ESP_OK) {
        adc_oneshot_chan_cfg_t chan_config = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
        adc_oneshot_config_channel(adc_handle, POT_ADC_CHANNEL, &chan_config);

        adc_cali_curve_fitting_config_t cali_cfg = {
            .unit_id = POT_ADC_UNIT, .chan = POT_ADC_CHANNEL,
            .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12
        };
        if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &adc_cali_handle) != ESP_OK) {
            adc_cali_handle = NULL;
        }
    }

    // Bus I2C y Sensor VL53L0X-V2
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = QWIIC_SDA_PIN,
        .scl_io_num = QWIIC_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    if (i2c_new_master_bus(&bus_cfg, &bus_handle) != ESP_OK) {
        bus_handle = NULL;
    }

    if (bus_handle != NULL) {
        if (vl53l0x_create(&tof_sensor, bus_handle) == ESP_OK) {
            if (vl53l0x_init(tof_sensor) == ESP_OK) {
                // Configuración de perfil de largo alcance sin modo continuo automático
                vl53l0x_set_profile(tof_sensor, VL53L0X_PROFILE_LONG_RANGE);
                vl53l0x_set_limit_check_enable(tof_sensor, VL53L0X_LIMIT_CHECK_SIGNAL_RATE_FINAL_RANGE, false);
                ESP_LOGI(TAG, "Sensor VL53L0X-V2 inicializado correctamente (Modo Single-Shot).");
            } else {
                ESP_LOGW(TAG, "El VL53L0X-V2 no respondió al comando de inicio.");
                vl53l0x_destroy(tof_sensor);
                tof_sensor = NULL;
            }
        } else {
            tof_sensor = NULL;
        }
    }
}

static float read_pot_mv(void) {
    if (!adc_handle) return 0.0f;
    uint32_t sum = 0;
    int raw = 0;
    for (int i = 0; i < OVERSAMPLE_N; i++) {
        adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw);
        sum += raw;
    }
    int avg = sum / OVERSAMPLE_N;
    int mv = 0;
    if (adc_cali_handle) {
        adc_cali_raw_to_voltage(adc_cali_handle, avg, &mv);
        return (float)mv;
    }
    return (float)avg * (3300.0f / 4095.0f);
}

// Lectura ToF por demanda (Single-Shot) en cada ciclo para evitar bloqueos
static uint16_t read_tof_mm(void) {
    if (tof_sensor == NULL) return 0xFFFF;
    vl53l0x_data_t data;

    if (vl53l0x_start_measurement(tof_sensor) == ESP_OK) {
        if (vl53l0x_get_data(tof_sensor, &data) == ESP_OK) {
            if (data.valid) return data.distance_mm;
        }
    }
    return 0xFFFF;
}

// --- CONTROLADOR DISCRETO PARA EL MOTOR A (Ángulo) ---
static float compute_controller_output_a(float current_error) {
    e_hist_a[4] = e_hist_a[3];
    e_hist_a[3] = e_hist_a[2];
    e_hist_a[2] = e_hist_a[1];
    e_hist_a[1] = e_hist_a[0];
    e_hist_a[0] = current_error;

    float u_k = (3.9809f * u_hist_a[0]) -
              (5.9427f * u_hist_a[1]) +
              (3.9427f * u_hist_a[2]) -
              (0.9809f * u_hist_a[3]) +
              (0.00273f * e_hist_a[3]) -
              (0.002674035f * e_hist_a[4]);

    // Anti-windup y saturación interna
    if (u_k > 512.0f)  u_k = 512.0f;
    if (u_k < -512.0f) u_k = -512.0f;

    u_hist_a[3] = u_hist_a[2];
    u_hist_a[2] = u_hist_a[1];
    u_hist_a[1] = u_hist_a[0];
    u_hist_a[0] = u_k;

    return u_k;
}

// --- TAREA PRINCIPAL Y LAZO DE CONTROL (50 Hz) ---
void app_main(void) {
    ESP_LOGI(TAG, "Iniciando sistema con VL53L0X-V2 (Single-Shot) y control dual a 50 Hz...");
    init_tb6612_pwm();
    init_peripherals();

    float pot_filt = 100.0f;
    float tof_filt = 50.0f;
    const float alpha_pot = 0.15f;
    const float alpha_tof = 0.25f;

    float setpoint_deg = 90.0f; // Referencia inicial para el Motor A
    char rx_buf[32];
    int rx_idx = 0;

    while (1) {
        // --- 1. LECTURA SERIAL NO BLOQUEANTE DESDE MATLAB ---
        char c;
        while (read(0, &c, 1) > 0) {
            if (c == '\n' || c == '\r') {
                if (rx_idx > 0) {
                    rx_buf[rx_idx] = '\0';
                    if (rx_buf[0] == 'R' && rx_buf[1] == ':') {
                        float new_val = atof(&rx_buf[2]);
                        if (new_val >= 0.0f && new_val <= 180.0f) {
                            setpoint_deg = new_val;
                        }
                    }
                    rx_idx = 0;
                }
            } else if (rx_idx < sizeof(rx_buf) - 1) {
                rx_buf[rx_idx++] = c;
            }
        }

        // --- 2. LECTURA Y FILTRADO DE SENSORES ---
        float pot_raw = read_pot_mv();
        pot_filt = (alpha_pot * pot_raw) + ((1.0f - alpha_pot) * pot_filt);

        uint16_t dist_raw = read_tof_mm();
        if (dist_raw != 0xFFFF) {
            tof_filt = (alpha_tof * (float)dist_raw) + ((1.0f - alpha_tof) * tof_filt);
        }

        // --- 3. CONVERSIÓN A GRADOS (Motor A) ---
        float angulo_actual = (pot_filt - 100.0f) * (180.0f / (2235.0f - 100.0f));
        if (angulo_actual < 0.0f) angulo_actual = 0.0f;
        if (angulo_actual > 180.0f) angulo_actual = 180.0f;

        // --- 4. ETAPA DE CONTROL MOTOR A (Ángulo) ---
        float error_angulo = setpoint_deg - angulo_actual;
        float raw_effort_a = compute_controller_output_a(error_angulo);
        int effort_a = (int)raw_effort_a;
        set_motor_a(effort_a);

        // --- 5. ETAPA DE CONTROL MOTOR B (Lineal con VL53L0X-V2) ---
        int effort_b = 0;
        if (tof_sensor != NULL && dist_raw != 0xFFFF && tof_filt < 1500.0f) {
            float dist_target = 50.0f; // Posición lineal objetivo: 50 mm
            float error_b = dist_target - tof_filt;

            if (fabs(error_b) > 3.0f) {
                effort_b = (int)(error_b * 10.0f);
            } else {
                effort_b = 0;
            }
        }
        set_motor_b(effort_b);

        // --- 6. TELEMETRÍA PARA MATLAB ---
        printf(">Set:%.1f,Act:%.1f,Err:%.1f,EffortA:%d,Dist:%.1f\r\n",
               setpoint_deg, angulo_actual, error_angulo, effort_a, tof_filt);
        fflush(stdout);

        // --- 7. RETARDO EXACTO PARA T = 0.02s (50 Hz) ---
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}