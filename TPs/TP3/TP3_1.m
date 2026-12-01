clc;clear;
%% FUNCIONES DE TRANSFERENCIA
s = tf('s');
G_sb = 56.28/(s^2 + 16.61*s + 158.9);
G_bc = 13.3/(s^2 + 3.5450*s);
G_total = G_sb*G_bc;

%% SUBSISTEMA SERVO-BARRA

A_sb = [0       1;
       -158.9  -16.61];

B_sb = [0;
        56.28];

C_sb = [1  0];

D_sb = 0;


%% SUBSISTEMA BARRA-CARRITO

A_bc = [0  1;
        0 -3.5450];

B_bc = [0;
        13.3];

C_bc = [1  0];

D_bc = 0;


%% MODELO COMPLETO [p, dp, theta, dtheta] (INTERCONEXION EN SERIE)

A = [A_bc          B_bc*C_sb;
     zeros(2,2)    A_sb];

B = [zeros(2,1);
     B_sb];

C = [1  0  0  0;
     0  0  1  0];

D = [0;
     0];

%% MODELO EN VARIABLES DE ESTADO
sys_sb = ss(A_sb,B_sb,C_sb,D_sb);
sys_bc = ss(A_bc,B_bc,C_bc,D_bc);
sys = ss(A,B,C,D);

%% MATRIZ DE OBSERVABILIDAD

O = obsv(A,C);

rango_O = rank(O);

disp('Matriz de observabilidad:');
disp(' ');
pretty(vpa(sym(O),5));

disp('Rango de la matriz de observabilidad:');
disp(rango_O);

%% OBSERVABILIDAD MIDIENDO SOLAMENTE p

C_p = [1  0  0  0];

O_p = obsv(A,C_p);

rango_p = rank(O_p);

disp(['Rango midiendo solamente la posicion: ', num2str(rango_p) ]);

%% OBSERVABILIDAD MIDIENDO SOLAMENTE theta

C_theta = [0  0  1  0];

O_theta = obsv(A,C_theta);

rango_theta = rank(O_theta);

disp(['Rango midiendo solamente el angulo: ', num2str(rango_theta)]);



%% DISCRETIZACION POR FORWARD 

Ts = 0.02;

Ad = eye(4) + Ts*A;
Bd = Ts*B;

Cd = C;
Dd = D;

sys_forward = ss(Ad,Bd,Cd,Dd,Ts);


%% DISCRETIZACION POR ZOH

sys_c = ss(A,B,C,D);

sys_zoh = c2d(sys_c,Ts,'zoh');

Ad_exacto = sys_zoh.A;
Bd_exacto = sys_zoh.B;
Cd_exacto = sys_zoh.C;
Dd_exacto = sys_zoh.D;

%% SIMULACION

t = 0:Ts:5;

% u = ones(length(t),1);  % Entrada escalon unitario
u = zeros(length(t),1);   % Entrada impulso
u(1) = 1/Ts;

% Sistema continuo
[y_c,t_c] = lsim(sys_c,u,t);

% Forward Euler
[y_forward,t_forward] = lsim(sys_forward,u,t);

% ZOH
[y_zoh,t_zoh] = lsim(sys_zoh,u,t);


%% COMPARACION DE LA POSICION

figure;

plot(t_c,y_c(:,1),'b','LineWidth',1.5);
hold on;
stairs(t_forward,y_forward(:,1),'r','LineWidth',1.5);
stairs(t_zoh,y_zoh(:,1),'g--','LineWidth',1.5);

grid on;
xlabel('Tiempo [s]');
ylabel('Posicion p');
title('Comparacion de la posicion del carrito');

legend('Continuo','Forward Euler','ZOH');


%% COMPARACION DEL ANGULO

figure;

plot(t_c,y_c(:,2),'b','LineWidth',1.5);
hold on;
stairs(t_forward,y_forward(:,2),'r','LineWidth',1.5);
stairs(t_zoh,y_zoh(:,2),'g--','LineWidth',1.5);

grid on;
xlabel('Tiempo [s]');
ylabel('Angulo \theta');
title('Comparacion del angulo de la barra');

legend('Continuo','Forward Euler','ZOH');

%% DISEÑO DEL OBSERVADOR

polos_CON = eig(A);
disp('Polos del sistema continuo:');
disp(" ");
polos_CON(1)=-1;
disp(polos_CON);


polos_RAPIDOS = 2*polos_CON;
polos_discretos = exp(polos_RAPIDOS*Ts);

disp('Polos discretos:');
disp(" ");
disp(polos_discretos);

%L = place(Ad_exacto',Cd_exacto',polos_discretos)';
L = place(Ad',Cd',polos_discretos)';
disp('Matriz de ganancias L:');
disp(" ");
pretty(vpa(sym(L),5));

%VERIFICO
polos_observador = eig(Ad-L*Cd);
disp('Polos obtenidos del observador:');
disp(" ");
disp(polos_observador);

%% VALOSRES DE K

% Polos deseados continuo
polos_continuos = [-2, -3, -8+8j, -8-8j];

% Conversion a discreto
polos_deseados = exp(polos_continuos*Ts);

%K = -acker(Ad_exacto, Bd_exacto, polos_deseados);
%Acl = Ad_exacto + Bd_exacto*K;
K = -acker(Ad, Bd, polos_deseados);
Acl = Ad + Bd*K;


eig(Acl)
disp('Valores de K:');
pretty(vpa(sym(K),5));

%%CALCULO DE F
K_ref= [-5.0181   -0.9617    0.1065   0.0115];
F=(Cd(1,:)*(eye(4)-Ad-(Bd*K_ref))^-1*Bd)^-1;

%% CONTROL POR REALIMENTACIÓN DE ESTADOS + ACCIÓN INTEGRAL

% 1. Sistema discreto aumentado (4 estados de la planta + 1 estado integrador q_k)
% Usa C_p = [1 0 0 0], Ad_exacto, Bd_exacto y Ts ya definidos arriba en TP3_1.m
A_aug = [Ad,   zeros(4,1);
        -C_p * Ts,    1];

B_aug = [Bd;
         0];

% Verificación de controlabilidad del sistema aumentado
disp('Rango de controlabilidad del sistema aumentado:');
disp(rank(ctrb(A_aug, B_aug)));

% 2. Polos deseados en continuo para cumplir ts < 2.5 s y Mp < 15%
% Par dominante: zeta = 0.65 (Mp ~ 6.8%), wn = 3.2 rad/s (ts ~ 1.92 s)
zeta = 0.4;
wn   = 3;
sigma = zeta * wn;
wd    = wn * sqrt(1 - zeta^2);

polos_continuos_int = [
    -sigma + 1j*wd;   % Polo dominante 1
    -sigma - 1j*wd;   % Polo dominante 2
    -5.5;             % Polo integral
    -8 + 8j;          % Polos rápidos de la barra (misma frecuencia que tu K anterior)
    -8 - 8j
];

polos_deseados_int = exp(polos_continuos_int * Ts);

% 3. Cálculo de K_aug = [K_base, H] con tu convención u = K*x + H*q
K_aug = -acker(A_aug, B_aug, polos_deseados_int);

K_int = K_aug(1:4);
H     = K_aug(5);

% Compensación porque en anidamiento_mas_accion_integral_TP3.ino se actualiza q_k
% ANTES de calcular u_k: u_k = K*x_k + H*(q_k + Ts*(ref - p_k))
K_int(1) = K_int(1) + H * Ts;

% Verificación de los polos reales de lazo cerrado tal como corre en el .ino
Acl_ino = [Ad + Bd*(K_int - H*Ts*C_p),  Bd*H;
          -C_p*Ts,                                   1];

disp('Polos reales a lazo cerrado en z (con orden del .ino):');
disp(eig(Acl_ino));

disp('Valores para copiar en anidamiento_mas_accion_integral_TP3.ino:');
fprintf('Matrix<1, 4> mat_K = { %.6f , %.6f , %.6f , %.6f };\n', K_int(1), K_int(2), K_int(3), K_int(4));
fprintf('Matrix<1, 1> H = { %.6f };\n\n', H);

%% 4. SIMULACIÓN CON OBSERVADOR Y SATURACIÓN DEL SERVO (ESCALÓN 0 -> 7 cm)
N_sim = length(t);
p_ref = 7 * ones(1, N_sim);

x_sim     = zeros(4, N_sim);
x_hat_sim = zeros(4, N_sim);
q_sim     = 0;
u_sim     = zeros(1, N_sim);

for k = 1:N_sim-1
    y_k     = Cd_exacto * x_sim(:, k);
    y_hat_k = Cd_exacto * x_hat_sim(:, k);
    
    % Exactamente las mismas líneas que en tu loop() de Arduino
    q_sim = q_sim + Ts * (p_ref(k) - x_hat_sim(1, k));
    u_raw = K_int * x_hat_sim(:, k) + H * q_sim;
    
    % Saturación física: constrain(93.0 - u_k, 50.0, 160.0) -> u_k en [-67, 43]
    u_sim(k) = max(min(u_raw, 43), -67);
    
    % Evolución de planta y observador
    x_sim(:, k+1)     = Ad_exacto * x_sim(:, k) + Bd_exacto * u_sim(k);
    x_hat_sim(:, k+1) = Ad_exacto * x_hat_sim(:, k) + Bd_exacto * u_sim(k) + L * (y_k - y_hat_k);
end
u_sim(N_sim) = u_sim(N_sim-1);

info_int = stepinfo(x_sim(1,:), t, 7);
fprintf('--- DESEMPEÑO SIMULADO ---\n');
fprintf('Tiempo de establecimiento (2%%): %.3f s\n', info_int.SettlingTime);
fprintf('Sobrepico porcentual:           %.2f %%\n', info_int.Overshoot);
fprintf('Pico de esfuerzo de control:    %.2f deg\n', max(abs(u_sim)));

figure;
subplot(2,1,1);
plot(t, p_ref, 'k--', 'LineWidth', 1.2); hold on;
plot(t, x_sim(1,:), 'b', 'LineWidth', 1.5);
plot(t, x_hat_sim(1,:), 'r:', 'LineWidth', 1.5);
grid on;
ylabel('Posicion p [cm]');
title('Control integral con observador (Simulacion TP3)');
legend('Referencia', 'p real', 'p estimada', 'Location', 'southeast');

subplot(2,1,2);
stairs(t, u_sim, 'm', 'LineWidth', 1.5);
grid on;
xlabel('Tiempo [s]');
ylabel('Accion de control u [deg]');

%% ANÁLISIS DE RESPUESTAS AL IMPULSO (SEGUIMIENTO SIMPLE CON MATRIZ F)

% 1. Carga de datos desde mediciones_impulsos.mat (solo estimaciones del observador)
med = load("mediciones_impulsos.mat");

t_imp      = double(med.out.tout(:));
p_est_imp  = double(med.out.d2(:)); % Posición estimada p_hat [cm]
dp_est_imp = double(med.out.d3(:)); % Velocidad lineal estimada dp_hat [cm/s]
th_est_imp = double(med.out.d5(:)); % Ángulo estimado theta_hat [deg]
w_est_imp  = double(med.out.d7(:)); % Velocidad angular estimada dtheta_hat [deg/s]

Ts = 0.02;

% 2. Ventanas aproximadas de los 5 impulsos resaltados en el gráfico
ventanas_imp = [
    12.5, 15.8;
    22.0, 25.0;
    55.0, 58.0;
    63.5, 66.2;
    89.0, 92.2
];

% Parámetros de recorte relativo al inicio del impulso (t_rel = 0)
t_pre  = 0.4; % [s] Tiempo previo al arranque
t_post = 2.6; % [s] Tiempo posterior al arranque (total 3.0 s por pulso)

n_pre  = round(t_pre / Ts);
n_post = round(t_post / Ts);
t_rel  = (-n_pre : n_post)' * Ts;
N_win  = length(t_rel);
N_imp  = size(ventanas_imp, 1);

% Matrices para almacenar los 5 pulsos de cada estado: [muestras x 5]
p_mat  = NaN(N_win, N_imp);
dp_mat = NaN(N_win, N_imp);
th_mat = NaN(N_win, N_imp);
w_mat  = NaN(N_win, N_imp);

umbral_inicio = 0.4; % [cm] Umbral de despegue de p_hat para alinear t = 0

for k = 1:N_imp
    idx_ini = find(t_imp >= ventanas_imp(k, 1), 1);
    idx_fin = find(t_imp >= ventanas_imp(k, 2), 1);
    
    % Buscar el primer instante dentro de la ventana donde p_hat supera el umbral
    offset = find(p_est_imp(idx_ini:idx_fin) > umbral_inicio, 1);
    idx0   = idx_ini + offset - 1;
    
    if ~isempty(idx0) && (idx0 - n_pre >= 1) && (idx0 + n_post <= length(t_imp))
        rango = (idx0 - n_pre) : (idx0 + n_post);
        % Se resta el offset basal previo al golpe para centrar en cero
        p_mat(:, k)  = p_est_imp(rango)  - mean(p_est_imp(idx0 - n_pre : idx0 - 2));
        dp_mat(:, k) = dp_est_imp(rango) - mean(dp_est_imp(idx0 - n_pre : idx0 - 2));
        th_mat(:, k) = th_est_imp(rango) - mean(th_est_imp(idx0 - n_pre : idx0 - 2));
        w_mat(:, k)  = w_est_imp(rango)  - mean(w_est_imp(idx0 - n_pre : idx0 - 2));
    end
end

% Promedios experimentales del observador
p_prom  = mean(p_mat,  2, 'omitnan');
dp_prom = mean(dp_mat, 2, 'omitnan');
th_prom = mean(th_mat, 2, 'omitnan');
w_prom  = mean(w_mat,  2, 'omitnan');

%% 3. Simulación del sistema a lazo cerrado sin integrador (Clase 9, diap. 10-11)
% Usa K_ref = [-5.0181, -0.9617, 0.1065, 0.0115] y F ya calculados en TP3_1.m
% Con r_k = 0: x_{k+1} = (Ad + Bd * K_ref) * x_k + B_pert * w_k
Acl_ref = Ad + Bd * K_ref;

% Golpe mecánico directo al carrito: inyecta velocidad inicial en dp (estado 2)
B_pert  = [0; 1; 0; 0];
C_all   = eye(4);
D_all   = zeros(4, 1);

sys_pert_ref = ss(Acl_ref, Bd *F, C_all, D_all, Ts);

t_sim_pos = (0 : n_post)' * Ts;
[y_sim_pos, ~] = impulse(sys_pert_ref, t_sim_pos);

% Escalar la amplitud del impulso simulado para igualar el pico promedio de p_hat
escala    = max(p_prom) / max(y_sim_pos(:, 1));
y_sim_pos = y_sim_pos * escala;

% Completar con ceros para t_rel < 0 así coincide el eje temporal [-t_pre, t_post]
y_sim = [zeros(n_pre, 4); y_sim_pos];

%% 4. Gráficos: Superposición + Promedio + Simulación para las 4 magnitudes
datos_exp  = {p_mat, dp_mat, th_mat, w_mat};
datos_prom = {p_prom, dp_prom, th_prom, w_prom};
titulos    = {
    'Posici\''on estimada ($\hat{p}$)', ...
    'Velocidad lineal estimada ($\hat{\dot{p}}$)', ...
    '\''Angulo estimado ($\hat{\theta}$)', ...
    'Velocidad angular estimada ($\hat{\dot{\theta}}$)'
};
unidades   = {
    'Posición p [cm]', ...
    'Velocidad lineal [cm/s]', ...
    'Ángulo \theta [\circ]', ...
    'Velocidad angular [\circ/s]'
};


for i = 1:4
    figure;hold on;
    
    % 5 realizaciones individuales (tenues)
    mat_actual = datos_exp{i};
    for k = 1:N_imp
        if k == 1
            plot(t_rel, mat_actual(:, k), 'Color', [0 0.4470 0.7410 0.30], ...
                'LineWidth', 1.0, 'DisplayName', 'Ensayos individuales');
        else
            plot(t_rel, mat_actual(:, k), 'Color', [0 0.4470 0.7410 0.30], ...
                'LineWidth', 1.0, 'HandleVisibility', 'off');
        end
    end
    
    % Promedio experimental del observador
    plot(t_rel, datos_prom{i}, 'Color', [0.8500 0.3250 0.0980], ...
        'LineWidth', 2.4, 'DisplayName', 'Promedio observador');
    
    % Respuesta simulada a lazo cerrado con K_ref
    stairs(t_rel, y_sim(:, i), 'k--', 'LineWidth', 1.8, ...
        'DisplayName', 'Simulación modelo');
    
    xline(0, ':k', 'LineWidth', 1.1, 'HandleVisibility', 'off');
    grid on;
    xlabel('Tiempo relativo al impulso [s]');
    ylabel(unidades{i});
    title(titulos{i}, 'Interpreter', 'latex');
    xlim([-t_pre, t_post]);
    
    if i == 1
        legend('Interpreter', 'latex', 'Location', 'northeast');
    end
    set(gcf, "Theme", "light");
end
