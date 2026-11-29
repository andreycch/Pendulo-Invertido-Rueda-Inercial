%{
  INICIO_CONTROL - parametros del modelo de Simulink (Assembly1.slx)
  Laboratorio de Control Automatico EL-5409, TEC

  Correr antes de simular. Necesita en la misma carpeta:
    estado_control.mat   funcion de transferencia G (para el PID)
    diseno_estados.mat   LQR y observador (lo genera diseno_estados.m)

  La reductora (9.6) ya esta dentro del modelo: los datos del motor son
  del eje del motor y NO se multiplican por la reduccion.
%}

clear; clc
addpath(genpath(fileparts(mfilename('fullpath'))));

% ======================= 1. MOTOR =======================
Ra = 18.4615;  La = 0.0013;              % armadura [ohm, H]
Kt = 0.03732045;  Kb = 0.03732045;       % torque [N*m/A] y fem [V*s/rad]
J_motor_rotor = 3.6e-6;  b_motor = 2.395e-6;
Vmax = 24;  Imax = 1.3;  wmax = 65.45;   % [V], [A], [rad/s]

% ======================= 2. BRAZO =======================
% En el modelo de Simscape la vertical esta en -30 grados.
theta_min = -65;  theta_max = 5;  theta_vertical = -30.00;
q_eq = deg2rad(theta_vertical);

% ======================= 3. PID DE COMPARACION =======================
load('estado_control.mat','G')
Ts = 0.005;  Tf = 0.01;
C  = pidtune(G,'PIDF',16);               % PID con filtro, a 16 rad/s
Kp = C.Kp;  Ki = C.Ki;  Kd = C.Kd;  N = 1/Tf;

% ======================= 4. LQR + OBSERVADOR =======================
load('diseno_estados.mat')               % Ao, Bo, Co, Do, Kx, Ts, Vsat, q_res

% ======================= 5. SUPERVISOR (swing-up + balance) =======================
thc   = deg2rad(15);                     % entra al balance si |theta| < 15 grados
wc    = 4;                               % ... y |theta_dot| < 4 rad/s
thout = deg2rad(20);                     % sale del balance si |theta| > 20 grados
wspin = 40;                              % velocidad de rueda a acumular [rad/s]

% Limite de corriente: |u - Kbe*w| <= Ulim  equivale a  |corriente| <= Imax
Kbe  = 9.6*Kb;
Ulim = Ra*Imax;

% ======================= 6. EMPUJONES =======================
Tp     = 0.001;                          % muestreo del bloque [s]
amps   = [0.1 0.2 0.3 0.4 0.5 0.6 0.7];  % torque de cada empujon [N*m]
t0     = 15;                             % primer empujon [s]
Tpush  = 10;                             % uno cada 10 s
dur    = 0.05;                           % duracion [s]
lado   = +1;                             % sentido (+1 / -1)

% Version anterior del bloque: ya no se usan, pero escenario_largo.m lee t1, t2, lado1 y lado2
tau_p = 0.7;  t1 = 15;  ang1 = deg2rad(14);  lado1 = +1;
t2 = 30;  ang2 = deg2rad(19);  lado2 = -1;

% ======================= 7. CONDICION INICIAL =======================
q0_junta = q_eq + deg2rad(3);            % arranca a 3 grados de la vertical (no usar al linealizar)