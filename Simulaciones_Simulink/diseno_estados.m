%{
  DISENO_ESTADOS - LQR y observador de Kalman
  Laboratorio de Control Automatico EL-5409, TEC

  Toma el modelo linealizado de Simscape, lo reduce a 3 estados
  [theta, theta_dot, phi_dot], calcula el LQR y el observador, y guarda
  en diseno_estados.mat lo que usa Simulink.

  Necesita en la misma carpeta: estado_control.mat (con sysd).
%}

load('estado_control.mat','sysd')
Ts = 0.005;  Vmax = 24;  Vsat = 21;      % muestreo [s], fuente y saturacion [V]
q_res = 2*pi/4096;                       % resolucion del AS5600 (12 bits) [rad]

% ======================= 1. MODELO REDUCIDO =======================
% Se toman solo los 3 estados que interesan del modelo de Simscape.
names = sysd.StateName;
it  = find(contains(names,'RotacionEje.Rz.q'));     % angulo del brazo
iwt = find(contains(names,'RotacionEje.Rz.w'));     % velocidad del brazo
iw  = find(contains(names,'Revoluci_n1.Rz.w'));     % velocidad de la rueda
[A,B] = ssdata(sysd);
idx = [it iwt iw];
Ar = A(idx,idx);  Br = B(idx);           % estados escalados (como salen de sysd)

% Paso a unidades fisicas (sysd trae los estados escalados por 0.5, 8 y 32)
esc = [sysd.C(1,it), sysd.C(2,iwt), sysd.C(3,iw)];
S3 = diag(esc);  Ms = diag(esc([1 3]));
Ap = S3*Ar/S3;   Bp = S3*Br;
Cm = [1 0 0; 0 0 1];                     % se miden theta y phi_dot

% ======================= 2. LQR =======================
K  = lqr(Ar, Br, diag([30 1 1]), 4/Vmax^2);   % Q y R
Kx = K ./ esc;                           % ganancia en unidades fisicas (u = -Kx*x)

% ======================= 3. OBSERVADOR DE KALMAN =======================
% Ruido de medicion: cuantizacion del AS5600 y 0.5 rad/s en la rueda
Rn = diag([(q_res/sqrt(12))^2, 0.5^2]);
G2 = [0 0; 1 0; 0 1];                    % el ruido de proceso entra en las aceleraciones
L  = lqe(Ar, G2, Cm, 0.01*eye(2), Rn);
Lq = S3*L/Ms;                            % ganancia en unidades fisicas

% Observador discreto (retenedor de orden cero, Ts = 5 ms)
obsd = c2d(ss(Ap - Lq*Cm, [Bp Lq], eye(3), zeros(3,3)), Ts, 'zoh');
Ao = obsd.A;  Bo = obsd.B;  Co = obsd.C;  Do = obsd.D;

% ======================= 4. GUARDAR =======================
save('diseno_estados.mat','Ao','Bo','Co','Do','Kx','Ts','Vsat','q_res')
fprintf('Kx = [%.4g %.4g %.4g]   (esperado: -175.4 -12.12 -0.8962)\n', Kx);