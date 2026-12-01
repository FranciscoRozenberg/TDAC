%% Script de graficación - Parte 2: Observador de Luenberger
%clear; clc; close all;
clc;

guardar_mediciones = 0;

%obs = load("mediciones_obs_1.mat");
%obs = load("mediciones_realimentacion2.mat");
%obs = load("mediciones_seg_ref2.mat");
obs = load("mediciones_seguidor_integral_1.mat");
%obs = load("mediciones_impulsos.mat");
t         = double(obs.out.tout(:));
p_med     = double(obs.out.d1(:));
p_est     = double(obs.out.d2(:));
dp_est    = double(obs.out.d3(:));
theta_med = double(obs.out.d4(:));
theta_est = double(obs.out.d5(:));
w_med     = double(obs.out.d6(:));
w_est     = double(obs.out.d7(:));
u_med     = double(obs.out.d8(:));

Ts = .02;

dp_calc = [p_med(1); diff(p_med)] / Ts;

%% Figura 1: Entrada de control u(t)
figure;
stairs(t, u_med, 'LineWidth', 1.5);
grid on;
xlabel('Tiempo [s]');
ylabel('Accion de Control u(t) [\circ]');
xlim([t(1), t(end)]);
set(gcf, "Theme", "light");
%close();
%% Figura 2: Posición del carrito p(t)

%sin referencia
figure;
plot(t, p_med, 'LineWidth', 1.4, 'DisplayName', 'Medicion (HC-SR04)'); hold on;
plot(t, p_est, 'LineWidth', 3,'LineStyle','--', 'DisplayName', 'Estimacion observador ($\hat{p}$)');
grid on;
xlabel('Tiempo [s]');
ylabel('Posición p [cm]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([t(1), t(end)]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_p_comp.svg");
    close();    
end


% con referencia
figure;
stairs(t, u_med, 'LineWidth', 1.5, 'DisplayName', 'Referencia','Color',[    1.0000    0.9090    0.3920]); hold on;
plot(t, p_med, 'LineWidth', 1.4, 'DisplayName', 'Medicion (HC-SR04)','Color',[0.1490    0.5490    0.8660]);
plot(t, p_est, 'LineWidth', 3,'LineStyle','--', 'DisplayName', 'Estimacion observador ($\hat{p}$)', 'Color',[0.9600    0.4660    0.1600]);
grid on;
xlabel('Tiempo [s]');
ylabel('Posición p [cm]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([t(1), t(end)]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_p_ref_comp.svg");
    close();    
end

%% Figura 3: Ángulo de la barra theta(t)
figure;
plot(t, theta_med, 'LineWidth', 1.4, 'DisplayName', 'Medicion (MPU6050)'); hold on;
plot(t, theta_est, 'LineWidth', 2,'LineStyle','--', 'DisplayName', 'Estimacion observador ($\hat{\theta}$)');
grid on;
xlabel('Tiempo [s]');
ylabel('Ángulo \theta [\circ]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([t(1), t(end)]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_angulo_comp.svg")
    close();    
end

%% Figura 4: Velocidad angular dtheta/dt(t)
figure;
plot(t, w_med, 'LineWidth', 1.4, 'DisplayName', 'Medicion giroscopio ($\omega$)'); hold on;
plot(t, w_est, 'LineWidth', 2,'LineStyle','--', 'DisplayName', 'Estimacion observador ($\hat{\dot{\theta}}$)');
grid on;
xlabel('Tiempo [s]');
ylabel('Velocidad angular [\circ/s]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([t(1), t(end)]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_omega_comp.svg")
    close();    
end

%% Figura 5: Velocidad lineal dp/dt(t)
figure;
plot(t, dp_calc, 'LineWidth', 1.2, 'DisplayName', 'Derivada numerica ($\dot{p}_{\mathrm{calc}}$)'); hold on;
plot(t, dp_est, 'LineWidth', 3,'LineStyle','--', 'DisplayName', 'Estimacion observador ($\hat{\dot{p}}$)');
grid on;
xlabel('Tiempo [s]');
ylabel('Velocidad lineal [cm/s]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([t(1), t(end)]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_dp_comp.svg")
    close();    
end

%% Análisis de respuestas al escalón usando la señal de Referencia

% Detección de flancos ascendentes y descendentes en la referencia
d_ref = diff(u_med);
idx_subidas = find(d_ref > 2.5) + 1;  % Saltos de 0 a 5 cm
idx_bajadas = find(d_ref < -2.5) + 1; % Saltos de 5 a 0 cm

% Filtrar el outlier inicial y el último flanco incompleto
idx_subidas = idx_subidas(t(idx_subidas) >= 20 & t(idx_subidas) <= 92);
idx_bajadas = idx_bajadas(t(idx_bajadas) >= 20 & t(idx_bajadas) <= 92);

% Ventana de visualización alrededor de cada flanco
t_pre  = 1.0; % [s] Tiempo previo al salto de referencia
t_post = 7.0; % [s] Tiempo posterior al salto de referencia

n_pre  = round(t_pre / Ts);
n_post = round(t_post / Ts);
t_rel  = (-n_pre : n_post)' * Ts;
N_win  = length(t_rel);

% --- 1. Extracción de escalones ascendentes ---
resp_subida = NaN(N_win, length(idx_subidas));
for k = 1:length(idx_subidas)
    idx0 = idx_subidas(k);
    if (idx0 - n_pre >= 1) && (idx0 + n_post <= length(p_med))
        %resp_subida(:, k) = p_med(idx0 - n_pre : idx0 + n_post);
        resp_subida(:, k) = p_est(idx0 - n_pre : idx0 + n_post);
    end
end
prom_subida = mean(resp_subida, 2, 'omitnan');

% --- 2. Extracción de escalones descendentes ---
resp_bajada = NaN(N_win, length(idx_bajadas));
for k = 1:length(idx_bajadas)
    idx0 = idx_bajadas(k);
    if (idx0 - n_pre >= 1) && (idx0 + n_post <= length(p_med))
        % resp_bajada(:, k) = p_med(idx0 - n_pre : idx0 + n_post);
        resp_bajada(:, k) = p_est(idx0 - n_pre : idx0 + n_post);
    end
end
prom_bajada = mean(resp_bajada, 2, 'omitnan');

%% Figura 6: Respuestas al escalón ascendentes superpuestas
figure;
hold on;
for k = 1:size(resp_subida, 2)
    plot(t_rel, resp_subida(:, k), 'LineWidth', 1.1, ...
        'Color', [0 0.4470 0.7410 0.35], ...
        'DisplayName', sprintf('Escalon %d ($t_0 = %.2f$ s)', k, t(idx_subidas(k))));
end
plot(t_rel, prom_subida, 'LineWidth', 2.8, 'Color', [0.8500 0.3250 0.0980], ...
    'DisplayName', 'Promedio de escalones ascendentes');
xline(0, '--k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on;
xlabel('Tiempo relativo al escalon [s]');
ylabel('Posicion p [cm]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([-t_pre, t_post]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_subidas_comp.png")
    close();    
end

%% Figura 7: Respuestas al escalón descendentes superpuestas
figure;
hold on;
for k = 1:size(resp_bajada, 2)
    plot(t_rel, resp_bajada(:, k), 'LineWidth', 1.1, ...
        'Color', [0 0.4470 0.7410 0.35], ...
        'DisplayName', sprintf('Escalón %d ($t_0 = %.2f$ s)', k, t(idx_bajadas(k))));
end
plot(t_rel, prom_bajada, 'LineWidth', 2.8, 'Color', [0.8500 0.3250 0.0980], ...
    'DisplayName', 'Promedio de escalones descendentes');
xline(0, '--k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on;
xlabel('Tiempo relativo al escalón [s]');
ylabel('Posición p [cm]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([-t_pre, t_post]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_bajadas_comp.svg")
    close();    
end


%% Figura 8: Comparación de promedios (Ascendente vs. Descendente)
base_subida = mean(prom_subida(1:n_pre), 'omitnan');
base_bajada = mean(prom_bajada(1:n_pre), 'omitnan');


figure;
plot(t_rel, prom_subida, 'LineWidth', 2.2, ...
    'DisplayName', 'Promedio de escalones ascendentes'); hold on;
plot(t_rel, 5-(prom_bajada), 'LineWidth', 2.2, 'LineStyle', '--', ...
    'DisplayName', 'Promedio de escalones descendentes invertido ($-\Delta p$)');
xline(0, '--k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on;
xlabel('Tiempo relativo al escalón [s]');
ylabel('Variación de posición $|\Delta p|$ [cm]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([-t_pre, t_post]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_promedios_comp.png")
    close();    
end

%% Figura 9: Comparación de promedios normalizados (Ascendente vs. Descendente)

figure;
plot(t_rel, prom_subida - base_subida, 'LineWidth', 2.2, ...
    'DisplayName', 'Promedio ascendente ($\Delta p$)'); hold on;
plot(t_rel, -(prom_bajada - base_bajada), 'LineWidth', 2.2, 'LineStyle', '--', ...
    'DisplayName', 'Promedio descendente invertido ($-\Delta p$)');
xline(0, '--k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on;
xlabel('Tiempo relativo al escalón [s]');
ylabel('Variación de posición $|\Delta p|$ [cm]');
legend('Interpreter', 'latex', 'Location', 'best');
xlim([-t_pre, t_post]);
set(gcf, "Theme", "light");

if guardar_mediciones == 1
    exportgraphics(gcf, "vector_promedios_norm_comp.png")
    close();    
end
