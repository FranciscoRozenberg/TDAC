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

 %% DISCRETIZACION POR FORWARD 

Ts = 0.02;

Ad = eye(4) + Ts*A;
Bd = Ts*B;

Cd = C;
Dd = D;

%% CONTROL CON ACCION INTEGRAL EN POSICION

Cp = [1 0 0 0];

A_aug_d = [Ad          zeros(4,1);
        -Cp         0];

B_aug_d = [Bd;
         0];

% Verificar controlabilidad
rank(ctrb(A_aug_d,B_aug_d))

%% POLOS DESEADOS

polos_continuos = [-10 -12.5 -12 -14 -15];

polos_discretos = exp(polos_continuos*Ts);

disp('Polos discretos deseados:');
disp(polos_discretos);

%% CALCULO DE GANANCIAS

G_d = place(A_aug_d,-B_aug_d,polos_discretos);

K_d = G_d(1:4);
H_d = G_d(5);

%% MATRIZ DE LAZO CERRADO

Acl_d = A_aug_d+B_aug_d*G_d;

%% VERIFICACION DE ESTABILIDAD

autovalores_d = eig(Acl_d);

disp('Ganancia K_d:');
disp(K_d);

disp('Ganancia H_d:');
disp(H_d);

disp('Autovalores del sistema discreto:');
disp(autovalores_d);

disp('Sistema estable:');
disp(all(abs(autovalores_d)<1));

G = zpk([], polos_discretos, 1,Ts);

[num, den] = tfdata(G, 'v');
G
step(G)