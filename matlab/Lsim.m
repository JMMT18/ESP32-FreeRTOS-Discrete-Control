clear; clc; close all;

%% 1. Lectura de CSV y asignación de variables
tab_servo = readtable('salida_lsim_servo.csv');
tab_n20   = readtable('salida_lsim_n20.csv');

t_servo = tab_servo{:, 1};
v_servo = tab_servo{:, 2};

t_n20   = tab_n20{:, 1};
d_n20   = tab_n20{:, 2};

Ts_servo = mean(diff(t_servo));
Ts_n20   = mean(diff(t_n20));

%% 2. Preprocesamiento: Unwrap de servo y condición inicial N20
theta_inst = (v_servo / 3.3) * (2*pi);
theta_cont = theta_inst;
for k = 2:length(theta_cont)
    delta = theta_cont(k) - theta_cont(k-1);
    if delta < -pi
        theta_cont(k:end) = theta_cont(k:end) + 2*pi;
    elseif delta > pi
        theta_cont(k:end) = theta_cont(k:end) - 2*pi;
    end
end
y_servo_id = theta_cont - theta_cont(1);

y0_n20   = d_n20(1);
y_n20_id = d_n20 - y0_n20;

%% 3. Corrección de advertencia 1: Anteponer muestras de equilibrio (zeros)
% Agregamos 10 muestras en reposo previo al escalón de 5V
n_pad = 10;

u_servo_pad = [zeros(n_pad, 1); 5 * ones(size(t_servo))];
y_servo_pad = [zeros(n_pad, 1); y_servo_id];

u_n20_pad = [zeros(n_pad, 1); 5 * ones(size(t_n20))];
y_n20_pad = [zeros(n_pad, 1); y_n20_id];

id_servo = iddata(y_servo_pad, u_servo_pad, Ts_servo);
id_n20   = iddata(y_n20_pad,   u_n20_pad,   Ts_n20);

%% 4. Estimación de modelos discretos (ARMAX y OE)
opt = armaxOptions('Display', 'off');
m_armax_servo = armax(id_servo, [2 2 2 1], opt);
m_oe_servo    = oe(id_servo,    [2 2 1]);

m_armax_n20   = armax(id_n20,   [2 2 2 1], opt);
m_oe_n20      = oe(id_n20,      [2 2 1]);

G_z_armax_servo = tf(m_armax_servo.B, m_armax_servo.A, Ts_servo);
G_z_oe_servo    = tf(m_oe_servo.B,    m_oe_servo.F,    Ts_servo);

G_z_armax_n20   = tf(m_armax_n20.B,   m_armax_n20.A,   Ts_n20);
G_z_oe_n20      = tf(m_oe_n20.B,      m_oe_n20.F,      Ts_n20);

%% 5. Corrección de advertencia 2: d2c robusto sin duplicación de orden
% Cancelamos polos espurios en z < 0 antes de d2c o usamos tustin
G_cont_servo = d2c(minreal(G_z_oe_servo, 1e-3), 'tustin');
G_cont_n20   = d2c(minreal(G_z_oe_n20,   1e-3), 'tustin');

%% 6. Despliegue de FT
fprintf('--- FT SERVO MG996R ---\n');
disp('G(s) Continua:'); tf(G_cont_servo)
disp('G(z) ARMAX:');    tf(G_z_armax_servo)
disp('G(z) OE:');       tf(G_z_oe_servo)

fprintf('--- FT MOTOR N20 ---\n');
disp('G(s) Continua:'); tf(G_cont_n20)
disp('G(z) ARMAX:');    tf(G_z_armax_n20)
disp('G(z) OE:');       tf(G_z_oe_n20)

%% 7. Simulación lsim sobre horizonte real (sin padding artificial)
u_eval_servo = 5 * ones(size(t_servo));
u_eval_n20   = 5 * ones(size(t_n20));

sim_cont_servo  = lsim(G_cont_servo,    u_eval_servo, t_servo);
sim_armax_servo = lsim(G_z_armax_servo, u_eval_servo, t_servo);
sim_oe_servo    = lsim(G_z_oe_servo,    u_eval_servo, t_servo);

sim_cont_n20  = lsim(G_cont_n20,    u_eval_n20, t_n20) + y0_n20;
sim_armax_n20 = lsim(G_z_armax_n20, u_eval_n20, t_n20) + y0_n20;
sim_oe_n20    = lsim(G_z_oe_n20,    u_eval_n20, t_n20) + y0_n20;

%% 8. Gráficas para fondo oscuro
c_real  = [1.00, 1.00, 1.00];
c_gs    = [0.93, 0.40, 0.13];
c_armax = [0.00, 0.85, 1.00];
c_oe    = [1.00, 0.88, 0.20];

figure('Position', [100 80 1100 650]);

subplot(2,1,1);
plot(t_servo, y_servo_id,       'Color', c_real,  'LineWidth', 1.8); hold on;
plot(t_servo, sim_cont_servo,  '--', 'Color', c_gs,    'LineWidth', 1.4);
plot(t_servo, sim_armax_servo, '-.', 'Color', c_armax, 'LineWidth', 1.2);
plot(t_servo, sim_oe_servo,    ':',  'Color', c_oe,    'LineWidth', 1.6); hold off;
grid on;
ylabel('Ángulo [rad]');
title('Servo MG996R - Medido vs lsim');
legend('Real', 'G(s)', 'G(z) ARMAX', 'G(z) OE', 'Location', 'northwest');

subplot(2,1,2);
plot(t_n20, d_n20,             'Color', c_real,  'LineWidth', 1.8); hold on;
plot(t_n20, sim_cont_n20,  '--', 'Color', c_gs,    'LineWidth', 1.4);
plot(t_n20, sim_armax_n20, '-.', 'Color', c_armax, 'LineWidth', 1.2);
plot(t_n20, sim_oe_n20,    ':',  'Color', c_oe,    'LineWidth', 1.6); hold off;
grid on;
xlabel('Tiempo [s]'); ylabel('Distancia [mm]');
title('Motor N20 - Medido vs lsim');
legend('Real', 'G(s)', 'G(z) ARMAX', 'G(z) OE', 'Location', 'northwest');