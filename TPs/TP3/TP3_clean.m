clc;clear;
%% FLAGS Y MODOS DEL SCRIPT
% Configuración inicial de modos y opciones de cálculo
discretizacion = 'FORWARD'; % FORWARD o ZOH 
mostrarGraficas = 1;
presentacion = 'PRESENTAR'; % PRESENTAR o FUNCIONAL

Ts = 0.02;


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
sys = ss(A,B,C,D);

%% MATRIZ DE OBSERVABILIDAD
O = obsv(A,C);

rango_O = rank(O);

disp('Matriz de observabilidad:');
disp(' ');
if strcmp(presentacion, 'PRESENTAR') == 1
    
    pretty(vpa(sym(O),5));
else
    disp(O)
end


disp(['Rango de la matriz de observabilidad: ', num2str(rango_O)]);

%% OBSERVABILIDAD MIDIENDO SOLAMENTE p

C_p = [1  0  0  0];

O_p = obsv(A,C_p);

rango_p = rank(O_p);

disp(['Rango midiendo solamente la posicion: ', num2str(rango_p) ]);

%% OBSERVABILIDAD MIDIENDO SOLAMENTE theta

C_theta = [0  0  1  0];

O_theta = obsv(A,C_theta);

rango_theta = rank(O_theta);

disp(['Rango midiendo solamente el angulo  : ', num2str(rango_theta)]);

%% DISCRETIZACION

if (strcmp(discretizacion,'FORWARD') == 1)
    % FORWARD
    Ad = eye(4) + Ts*A;
    Bd = Ts*B;
    Cd = C;
    Dd = D;
    sys_d = ss(Ad,Bd,Cd,Dd,Ts);
else
    % ZOH
    sys_d = c2d(sys,Ts,'zoh');
    Ad = sys_d.A;
    Bd = sys_d.B;
    Cd = sys_d.C;
    Dd = sys_d.D;
end

%% SIMULACION

t = 0:Ts:5;

% u = ones(length(t),1);  % Entrada escalon unitario

% Entrada impulso
u = zeros(length(t),1);   
u(1) = 1/Ts;

% Sistema continuo
[y_c,t_c] = lsim(sys,u,t);

% Forward Euler
[y_d,t_d] = lsim(sys_d,u,t);


%% COMPARACION DE LA POSICION

figure();

plot(t_c,y_c(:,1),'b','LineWidth',1.5);
hold on;
stairs(t_d,y_d(:,1),'r--','LineWidth',1.5);

grid on;
xlabel('Tiempo [s]');
ylabel('Posicion p');
title('Comparacion de la posicion del carrito');

legend('Continuo','Discreto');


%% COMPARACION DEL ANGULO

figure();

plot(t_c,y_c(:,2),'b','LineWidth',1.5);
hold on;
stairs(t_d,y_d(:,2),'r--','LineWidth',1.5);

grid on;
xlabel('Tiempo [s]');
ylabel('Angulo \theta');
title('Comparacion del angulo de la barra');

legend('Continuo','Discreto');

%% DISEÑO DEL OBSERVADOR

polos_con = eig(A);
disp('Polos del sistema continuo:');
disp(" ");
polos_con(1)=-1;

if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(polos_con),5));
else
    disp(polos_con)
end
disp(" ");

polos_rapidos = 2*polos_con;
polos_discretos = exp(polos_rapidos*Ts);

disp('Polos discretos:');
disp(" ");

if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(polos_discretos),5));
else
    disp(polos_discretos)
end

L = place(Ad'       ,Cd'       ,polos_discretos)';
disp('Matriz de ganancias L:');
disp(" ");

if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(L),5));
else
    disp(L)
end

disp(" ");

% VERIFICACION
polos_observador = eig(Ad-L*Cd);
disp('Polos obtenidos del observador:');
disp(" ");

if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(polos_observador),5));
else
    disp(polos_observador)
end

disp(" ");

%% VALORES DE K

% Polos deseados continuo
% polos_continuos = [-2, -3, -8+8j, -8-8j]; % Intento 1

polos_continuos = [ -2.7800 + 8.1954i
                    -2.7800 - 8.1954i
                    -6.7095 + 3.9597i
                    -6.7095 - 3.9597i ]; % Intento 2


% Conversion a discreto
polos_deseados = exp(polos_continuos*Ts);

K = -acker(Ad, Bd, polos_deseados);
Acl = Ad + Bd*K;

disp('Polos de la matriz del sistema a lazo cerrado:');
disp(" ");
if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(eig(Acl)),5));
else
    disp(eig(Acl))
end
disp(" ")

disp('Valores de K:');
disp(" ");

if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(K),5));
else
    disp(K)
end

disp(" ");

% GRAFICAR RESPUESTA LAZO CERRADO
sys_lc = ss(Acl, B, C, D, Ts);
[y_lc,t_lc] = lsim(sys_lc,u,t);


figure();

stairs(t_lc,y_lc(:,1),'b','LineWidth',1.5);
hold on;
grid on;
xlabel('Tiempo [s]');
ylabel('Posicion p');
title('Respuesta al impulso controlada de la posicion del carrito');

%% CALCULO DE F
% K= [-5.0181   -0.9617    0.1065   0.0115];

F=(Cd(1,:)*(eye(4)-Ad-(Bd*K))^-1*Bd)^-1;

%% CONTROL POR REALIMENTACIÓN DE ESTADOS + ACCIÓN INTEGRAL
% Sistema discreto aumentado (4 estados de la planta + 1 estado integrador q_k)

A_aug = [Ad,   zeros(4,1);
        -C_p * Ts,    1];

B_aug = [Bd;
         0];

% Verificación de controlabilidad del sistema aumentado
disp(['Rango de controlabilidad del sistema aumentado: ', num2str(rank(ctrb(A_aug, B_aug)))]);

%% Polos deseados y continuos

% Par dominante, primer opcion probada: zeta = 0.65 (Mp ~ 6.8%), wn = 3.2 (ts ~ 1.92 s)

% VIBRA DEMASIADO
% zeta = 0.4; % Amortiguamiento
% wn   = 3;   % Frecuencia de natural
% sigma = zeta * wn;
% w    = wn * sqrt(1 - zeta^2);
% 
% polos_continuos_int = [
%     -sigma + 1j*w;   % Polo dominante 1
%     -sigma - 1j*w;   % Polo dominante 2
%     -5.5;            % Polo integral
%     -8 + 8j;         % Polos rápidos de la barra
%     -8 - 8j
% ];

% MINIMAS VIBRACIONES OBTENIDAS
zeta = 0.87; % Amortiguamiento
wn   = 2.86;   % Frecuencia de natural
sigma = zeta * wn;
w    = wn * sqrt(1 - zeta^2);

polos_continuos_int = [
    -sigma + 1j*w;   % Polo dominante 1
    -sigma - 1j*w;   % Polo dominante 2
    -1.5;            % Polo integral
    -5.4 + 1j;       % Polos rápidos de la barra
    -5.4 - 1j
    ];

polos_deseados_int = exp(polos_continuos_int * Ts);

%% Cálculo de K_aug = [K_base, H]
K_aug = -acker(A_aug, B_aug, polos_deseados_int);

K_int = K_aug(1:4);
H     = K_aug(5);

% Compensación, u_k = K*x_k + H*(q_k + Ts*(ref - p_k))
K_int(1) = K_int(1) + H * Ts;

% Verificación de los polos reales de lazo cerrado tal como corre en el .ino
Acl_ino = [ Ad + Bd*(K_int - H*Ts*C_p),  Bd*H ;
           -C_p*Ts                    ,  1   ];
disp(" ");
disp('Polos reales a lazo cerrado en z:');
disp(" ");
if strcmp(presentacion, 'PRESENTAR') == 1

    pretty(vpa(sym(eig(Acl_ino)),5));
else
    disp(eig(Acl_ino))
end
disp(" ")

disp('Valores para copiar en Arduino:');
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
    y_k     = Cd * x_sim(:, k);
    y_hat_k = Cd * x_hat_sim(:, k);
    
    q_sim = q_sim + Ts * (p_ref(k) - x_hat_sim(1, k));
    u_raw = K_int * x_hat_sim(:, k) + H * q_sim;
    
    % Saturación
    u_sim(k) = max(min(u_raw, 43), -67);
    
    % Evolución de planta y observador
    x_sim(:, k+1)     = Ad * x_sim(:, k) + Bd * u_sim(k);
    x_hat_sim(:, k+1) = Ad * x_hat_sim(:, k) + Bd * u_sim(k) + L * (y_k - y_hat_k);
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
title('Control integral con observador');
legend('Referencia', 'p real', 'p estimada', 'Location', 'southeast');

subplot(2,1,2);
stairs(t, u_sim, 'm', 'LineWidth', 1.5);
grid on;
xlabel('Tiempo [s]');
ylabel('Accion de control u [deg]');

%% ANÁLISIS DE RESPUESTAS AL IMPULSO (SEGUIMIENTO SIMPLE CON MATRIZ F)

% Carga de datos (solo estimaciones del observador)
med = load("mediciones_impulsos.mat");

t_imp      = double(med.out.tout(:));
p_est_imp  = double(med.out.d2(:)); % Posición estimada p_hat [cm]
dp_est_imp = double(med.out.d3(:)); % Velocidad lineal estimada dp_hat [cm/s]
th_est_imp = double(med.out.d5(:)); % Ángulo estimado theta_hat [deg]
w_est_imp  = double(med.out.d7(:)); % Velocidad angular estimada dtheta_hat [deg/s]

% Ventanas aproximadas de 5 impulsos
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

% Matrices para almacenar los 5 pulsos de cada estado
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

%% Simulación del sistema a lazo cerrado sin integrador
% Con r_k = 0: x_{k+1} = (Ad + Bd * K) * x_k + B_pert * w_k
Acl_ref = Ad + Bd * K;

% Inyectar velocidad inicial en dp (estado 2)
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

%% Gráficos: Superposición + Promedio + Simulación para las 4 magnitudes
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
    
    % Respuesta simulada a lazo cerrado con K
    stairs(t_rel, y_sim(:, i), 'k--', 'LineWidth', 1.8, ...
        'DisplayName', 'Simulación modelo');
    
    xline(0, ':k', 'LineWidth', 1.1, 'HandleVisibility', 'off');
    grid on;
    xlabel('Tiempo relativo al impulso [s]');
    ylabel(unidades{i});
    title(titulos{i}, 'Interpreter', 'latex');
    xlim([-t_pre, t_post]);
    legend('Interpreter', 'latex', 'Location', 'northeast');
    set(gcf, "Theme", "light");
end
