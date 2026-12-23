# ESP32 FreeRTOS Discrete Control and Telemetry Studio

A fourth-order discrete controller implemented in C using **ESP-IDF** and **FreeRTOS** on an ESP32, paired with a **30 FPS Python Flet** real-time telemetry and motor-control GUI, Simulink/Simscape control models, and a SolidWorks motor mount.

Developed for the Advanced Control Topics laboratory at Universidad Militar Nueva Granada (Colombia), 2026.

## Architecture

```mermaid
flowchart LR
  POT["Potentiometer<br>(GPIO 20 / ADC1_CH4<br>256x Oversampling)"] --> MCU["ESP32 (ESP-IDF / FreeRTOS)<br>4th-Order Discrete Controller (C)"]
  TOF["VL53L0X ToF Laser<br>(I2C SDA 7 / SCL 8)"] --> MCU
  MCU -- "20 kHz 10-bit LEDC PWM<br>GPIO 4 / 2 + Dir Pins" --> HB["TB6612 Dual H-Bridge<br>Motors A & B"]
  MCU <-- "UART 115200 baud<br>Pot_mV / Dist_mm / SDM_Density" --> GUI["Python Flet GUI<br>(30 FPS Live Charts + Motor Control)"]
```

## Hardware Pinout (`firmware/main/Lab2.c`)

| Function | ESP32 Pin / Channel | Notes |
| :--- | :--- | :--- |
| TB6612 Standby (`STBY`) | `GPIO 5` | Output, active high |
| Motor A PWM (`PWMA`) | `GPIO 4` | LEDC CH0, 20 kHz, 10-bit, clamped to 512/1023 |
| Motor A Direction (`AIN1`, `AIN2`) | `GPIO 6`, `GPIO 1` | H-bridge direction inputs |
| Motor B PWM (`PWMB`) | `GPIO 2` | LEDC CH1, 20 kHz, 10-bit |
| Motor B Direction (`BIN1`, `BIN2`) | `GPIO 3`, `GPIO 36` | H-bridge direction inputs |
| Potentiometer ADC | `GPIO 20` (`ADC1_CH4`) | Calibrated oneshot ADC, 256x oversampling |
| VL53L0X ToF Sensor (I2C) | `SDA: GPIO 7`, `SCL: GPIO 8` | Uses `pkolt__vl53l0x` ESP-IDF component |

## Repository Layout

```text
firmware/   ESP-IDF C/CMake project (FreeRTOS task, LEDC PWM, I2C ToF, calibrated ADC)
gui/        Python Flet desktop app (live charts at 30 FPS, serial monitor, motor sliders)
matlab/     Control design live script, Simulink models, and Simscape optocoupler (.ssc)
cad/        SolidWorks motor mount part (Base_Motor_1.SLDPRT)
```

## Build and Run

### Firmware (ESP-IDF)

```bash
cd firmware
idf.py build flash monitor -p <PORT>
```

The VL53L0X driver is fetched automatically via the ESP-IDF Component Manager (`firmware/main/idf_component.yml`).

### Desktop GUI (Python Flet)

```bash
cd gui
pip install -r requirements.txt
python main.py
```

Select the serial port (default `115200` baud) to plot potentiometer voltage (`Pot_mV`) and ToF distance (`Dist_mm`) live, switch motor control modes, and command PWM duty cycles.

## Author

Juan Manuel Moreno Toledo, Mechatronics Engineering, Universidad Militar Nueva Granada (Colombia).
