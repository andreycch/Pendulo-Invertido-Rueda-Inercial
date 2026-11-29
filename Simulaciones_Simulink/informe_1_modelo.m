%{
  INFORME_1_MODELO - datos del modelo y del controlador para el informe
  Laboratorio de Control Automatico EL-5409, TEC

  Calcula e imprime: parametros de la planta, modelo linealizado, LQR,
  observador de Kalman, implementacion discreta y margenes de estabilidad.

  Correr despues de inicio_control. Guarda en la carpeta datos_informe:
    resumen_modelo.txt   todo lo que se imprime
    modelo.mat           matrices y parametros (lo usa grafica_angulo.m)
    margenes_discreto.png y nyquist_discreto.png
  No modifica el modelo ni los archivos de diseno.
%}

if ~exist('Ra','var'), error('Corre inicio_control primero.'); end
mdl = 'Assembly1';  load_system(mdl);
carpeta = 'datos_informe';  if ~exist(carpeta,'dir'), mkdir(carpeta); end
txt = fullfile(carpeta,'resumen_modelo.txt');
diary off;  if exist(txt,'file'), delete(txt); end
diary(txt);                              % todo lo impreso se guarda en el .txt

% ======================= 0. COMPROBACION DE CONSISTENCIA =======================
% Avisa si las masas del modelo cambiaron despues de linealizar.
fprintf('===== 0. Comprobacion de consistencia =====\n');
bz = datos_solido(mdl,'Brazo_2_RIGID');
fprintf('Masa del brazo en el modelo ahora: %.5f kg   (CAD macizo: 0.10557 kg, impreso al 20%%: 0.03533 kg)\n', bz.m);
d1 = dir('estado_control.mat');  d2 = dir(which('Assembly1_DataFile.m'));
fprintf('estado_control.mat (linealizacion): %s\n', d1.date);
fprintf('Assembly1_DataFile.m (masas):       %s\n', d2.date);
if d2.datenum > d1.datenum
    fprintf(['AVISO: el archivo de datos es mas nuevo que la linealizacion. Si cambiaste la masa del brazo despues de\n' ...
             '       linealizar, las matrices de este informe corresponden al brazo anterior y no al actual.\n' ...
             '       Para que todo sea consistente: linealizar, diseno_estados, inicio_control y volver a correr este script.\n']);
end

% ======================= 1. PARAMETROS DE LA PLANTA =======================
% Masas e inercias de cada pieza, leidas del modelo de Simscape
fprintf('\n===== 1. Parametros de la planta =====\n');
piezas = {'Brazo_2_RIGID','Eje_3_RIGID','Motor_1_RIGID','Agarre1_1_RIGID','Agarre2_1_RIGID','Volante_1_RIGID'};
m = 0;
for i = 1:numel(piezas)
    p = datos_solido(mdl,piezas{i});
    m = m + p.m;
    fprintf('  %-18s %.4f kg   CoM = %s m   MoI = %s kg*m^2\n', piezas{i}, p.m, mat2str(p.com,4), mat2str(p.moi,4));
end
fprintf('m (conjunto movil: brazo + agarres + eje + motor + volante) = %.4f kg\n', m);
vol = datos_solido(mdl,'Volante_1_RIGID');
Jw  = max(vol.moi);
fprintf('J_w (volante, inercia axial = mayor momento principal) = %.4g kg*m^2   (momentos: %s)\n', Jw, mat2str(vol.moi,4));

% Modelo reducido a 3 estados en unidades fisicas (igual que en diseno_estados.m)
S = load('estado_control.mat','sysd','linsys1','G');
sysd = S.sysd;  linsys1 = S.linsys1;  Gf = S.G;
names = sysd.StateName;
it  = find(contains(names,'RotacionEje.Rz.q'));
iwt = find(contains(names,'RotacionEje.Rz.w'));
iw  = find(contains(names,'Revoluci_n1.Rz.w'));
[A,B] = ssdata(sysd);
idx = [it iwt iw];
Ar = A(idx,idx);  Br = B(idx);
esc = [sysd.C(1,it), sysd.C(2,iwt), sysd.C(3,iw)];
S3 = diag(esc);  Ms = diag(esc([1 3]));
Ap = S3*Ar/S3;   Bp = S3*Br;
Cm = [1 0 0; 0 0 1];

% l y J no se miden: se despejan del modelo linealizado
%   theta_ddot = [m*g*l*theta - (Kbe/Ra)*(u - Kbe*w)] / (J - Jw)
Jp  = Kbe/(Ra*abs(Bp(2)));                 % J - J_w
mgl = abs(Ap(2,1))*Jp;                     % m g l
l   = mgl/(m*9.81);
Jt  = Jp + Jw;
chk = abs(Ap(2,3))/(Kbe^2/(Ra*Jp));
fprintf('\nIdentificados del modelo linealizado (no medidos directamente):\n');
fprintf('  J (conjunto movil respecto al pivote)  = %.4g kg*m^2   (J - J_w = %.4g)\n', Jt, Jp);
fprintf('  m*g*l = %.4g N*m   ->   l (pivote a centro de masa) = %.4g m   usando m = %.4f kg\n', mgl, l, m);
fprintf('  comprobacion de consistencia (debe ser cercana a 1): %.2f\n', chk);
fprintf('  polo inestable = %.4g rad/s\n', max(real(eig(Ap))));

fprintf('\nParametros del motor en el workspace (los que usa el modelo):\n');
fprintf('  Ra = %g ohm   La = %g H   Kt = %g N*m/A   Kb = %g V*s/rad   b = %g N*m*s/rad   J_m = %g kg*m^2\n', Ra, La, Kt, Kb, b_motor, J_motor_rotor);
fprintf('  N = 9.6 (reductora, ya incluida en el modelo)   Kbe = N*Kb = %g   Vmax = %g V   Imax = %g A   wmax = %g rad/s\n', Kbe, Vmax, Imax, wmax);
fprintf('\nParametros de los bloques de motor que lee Simscape:\n');
bm = find_system(mdl,'SearchDepth',1,'RegExp','on','Name','Motor');
for i = 1:numel(bm)
    if contains(bm{i},'RIGID'), continue; end
    fprintf('  Bloque %s\n', strrep(bm{i},newline,' '));
    try
        dp = get_param(bm{i},'DialogParameters');  f = fieldnames(dp);
        for j = 1:numel(f)
            try, v = get_param(bm{i},f{j}); if ischar(v), fprintf('     %s = %s\n', f{j}, v); end, catch, end
        end
    catch
        fprintf('     (no se pudieron leer los parametros)\n');
    end
end

% ======================= 2. MODELO LINEALIZADO =======================
fprintf('\n===== 2. Modelo linealizado (3 estados: theta [rad], theta_dot [rad/s], phi_dot [rad/s]) =====\n');
Pred = sysd([1 3],1);  Pfull = linsys1([1 3],1);
fprintf('Entrada u = voltaje [V]; salidas medidas y = [theta; phi_dot].\n');
fprintf('A = %s\n', mat2str(Ap,6));
fprintf('B = %s\n', mat2str(Bp,6));
fprintf('C = %s\n', mat2str(Cm,6));
fprintf('Estados del modelo en el archivo de diseno estan escalados por %s\n', mat2str(esc,6));
fprintf('\ntheta/u (planta reducida), forma zpk:\n');  disp(zpk(Pred(1)));
fprintf('theta/u, forma tf:\n');  disp(tf(Pred(1)));
fprintf('phi_dot/u, forma zpk:\n');  disp(zpk(Pred(2)));
fprintf('Polos de la planta reducida: %s\n', mat2str(sort(pole(Pred)),5));
fprintf('Ceros de theta/u:            %s\n', mat2str(zero(Pred(1)),5));
fprintf('Ceros de phi_dot/u:          %s\n', mat2str(zero(Pred(2)),5));
fprintf('Planta completa (con corriente y filtro): %d estados, polos: %s\n', size(linsys1.A,1), mat2str(sort(pole(Pfull)),4));
fprintf('G(s) limpia usada para el PID (estado_control.mat):\n');  disp(Gf);

% ======================= 3. CONTROLADOR LQR =======================
fprintf('\n===== 3. Controlador LQR =====\n');
Q = diag([30 1 1]);  R = 4/Vmax^2;
K  = lqr(Ar, Br, Q, R);
Kx = K ./ esc;
fprintf('Q = diag(%s) sobre los estados escalados del diseno (equivale a diag(%s) en unidades fisicas)\n', mat2str(diag(Q)',4), mat2str((diag(Q)./esc(:).^2)',4));
fprintf('R = 4/Vmax^2 = %.5g   (Vmax = %g V)\n', R, Vmax);
fprintf('K (estados escalados) = %s\n', mat2str(K,6));
fprintf('Kx (unidades fisicas, u = -Kx*x) = %s\n', mat2str(Kx,6));
fprintf('Polos del lazo cerrado eig(A - B*K): %s\n', mat2str(sort(eig(Ar - Br*K)),5));
fprintf('Controlabilidad: rank(ctrb(A,B)) = %d (estados escalados), %d (unidades fisicas)\n', rank(ctrb(Ar,Br)), rank(ctrb(Ap,Bp)));

% ======================= 4. OBSERVADOR DE KALMAN =======================
fprintf('\n===== 4. Observador de Kalman =====\n');
D = load('diseno_estados.mat');
q_res = D.q_res;
Qn = 0.01*eye(2);  Rn = diag([(q_res/sqrt(12))^2, 0.5^2]);  G2 = [0 0; 1 0; 0 1];
L  = lqe(Ar, G2, Cm, Qn, Rn);
Lq = S3*L/Ms;
fprintf('Ruido de proceso Qn = 0.01*I (entra por la aceleracion y la aceleracion de la rueda; G = %s)\n', mat2str(G2));
fprintf('Ruido de medicion Rn = diag([(q_res/sqrt(12))^2, 0.5^2]) = diag(%s)\n', mat2str(diag(Rn)',4));
fprintf('   q_res = 2*pi/4096 = %.4g rad (%.3f grados): cuantizacion del AS5600 de 12 bits;  0.5 rad/s: ruido de la velocidad de la rueda\n', q_res, rad2deg(q_res));
fprintf('Ganancia L (estados escalados) = %s\n', mat2str(L,6));
fprintf('Ganancia Lq (unidades fisicas) = %s\n', mat2str(Lq,6));
fprintf('Polos del observador continuo eig(A - Lq*C): %s\n', mat2str(sort(eig(Ap - Lq*Cm)),5));
fprintf('Polos del observador discreto eig(Ao):       %s\n', mat2str(sort(eig(D.Ao)),5));
fprintf('   equivalentes continuos log(z)/Ts:         %s\n', mat2str(sort(log(eig(D.Ao))/D.Ts),5));
if max(abs(D.Kx - Kx)) > 1e-6*max(abs(Kx))
    fprintf('AVISO: Kx de diseno_estados.mat difiere del recalculado (max dif = %.3g). Los margenes usan el de diseno_estados.mat.\n', max(abs(D.Kx - Kx)));
else
    fprintf('Kx de diseno_estados.mat coincide con el recalculado.\n');
end

% ======================= 5. IMPLEMENTACION DISCRETA =======================
fprintf('\n===== 5. Implementacion discreta =====\n');
fprintf('Ts = %g s (%g Hz)\n', D.Ts, 1/D.Ts);
fprintf('Observador discretizado con c2d(..., Ts, ''zoh''); controlador u = -Kx*xh calculado cada Ts.\n');
Pd = c2d(ss(Ap,Bp,Cm,zeros(2,1)), D.Ts, 'zoh');
fprintf('Planta reducida discretizada (zoh): Ad = %s\n', mat2str(Pd.A,6));
fprintf('                                    Bd = %s\n', mat2str(Pd.B,6));
fprintf('Observador discreto: x_h(k+1) = Ao*x_h(k) + Bo*[u; theta; phi_dot]\n');
fprintf('   Ao = %s\n', mat2str(D.Ao,6));
fprintf('   Bo = %s\n', mat2str(D.Bo,6));
fprintf('Saturacion de voltaje Vsat = %g V;  limite de corriente: |u - Kbe*w| <= Ulim = Ra*Imax = %g V  (Imax = %g A)\n', D.Vsat, Ulim, Imax);
fprintf('\nBloques del modelo que representan el hardware:\n');
listar_hw(mdl);

% ======================= 7. MARGENES DE ESTABILIDAD =======================
% El lazo se abre en la entrada de voltaje de la planta (incluye observador y muestreo).
% Ojo: en el caso discreto, MATLAB da el margen de retardo en MUESTRAS, no en segundos.
fprintf('\n===== 7. Margenes (lazo abierto en la entrada de voltaje, con observador y muestreo) =====\n');
Cd = ss(D.Ao - D.Bo(:,1)*D.Kx, D.Bo(:,2:3), -D.Kx, 0, D.Ts);
Cc = ss(Ap - Bp*D.Kx - Lq*Cm, Lq, -D.Kx, 0);
Ld = -(Cd*c2d(Pfull, D.Ts, 'zoh'));       % lazo discreto con la planta completa (convencion de realimentacion negativa)
Lc = -(Cc*Pfull);                         % lazo continuo con la planta completa
Mg = allmargin(Ld);  Mgc = allmargin(Lc);
mostrar_margenes('Discreto (planta completa, ZOH, Ts)', Mg);
mostrar_margenes('Continuo (planta completa, sin muestreo)', Mgc);
try
    dm = diskmargin(Ld);
    fprintf('Margen de disco (discreto): GM = [%.3g %.3g], PM = %.3g grados\n', dm.GainMargin(1), dm.GainMargin(2), dm.PhaseMargin(2));
catch
end
fprintf('Nota: la planta es inestable en lazo abierto; el margen de ganancia inferior (<1) es la reduccion de ganancia que se tolera.\n');
try
    fig = figure('Color','w','Visible','off');  margin(Ld);  grid on;
    exportgraphics(fig, fullfile(carpeta,'margenes_discreto.png'), 'Resolution', 200);  close(fig);
    fig = figure('Color','w','Visible','off');  nyquist(Ld);  grid on;
    exportgraphics(fig, fullfile(carpeta,'nyquist_discreto.png'), 'Resolution', 200);  close(fig);
catch ME
    fprintf('(No se pudieron guardar las graficas de margenes: %s)\n', ME.message);
end

% ======================= GUARDAR =======================
save(fullfile(carpeta,'modelo.mat'), 'm','l','Jt','Jw','mgl','Ap','Bp','Cm','Ar','Br','esc','Q','R','K','Kx','Qn','Rn','L','Lq', ...
     'Pd','Mg','Mgc','Ra','La','Kt','Kb','b_motor','J_motor_rotor','Kbe','Vmax','Imax');
fprintf('\nGuardado: %s\\resumen_modelo.txt y modelo.mat\n', carpeta);
diary off;
fprintf('Listo. Manda el contenido de datos_informe\\resumen_modelo.txt\n');

% ======================= FUNCIONES LOCALES =======================

% Masa, centro de masa e inercias de una pieza del modelo
function p = datos_solido(mdl, pieza)
    s = find_system([mdl '/' pieza],'LookUnderMasks','all','FollowLinks','on','Name','Solid');
    b = s{1};
    p.m = slResolve(get_param(b,'Mass'), b);
    try, p.com = slResolve(get_param(b,'CenterOfMass'), b);       catch, p.com = [NaN NaN NaN]; end
    try, p.moi = slResolve(get_param(b,'MomentsOfInertia'), b);   catch, p.moi = [NaN NaN NaN]; end
end

% Lista los bloques que representan el hardware (cuantizador, retenedores, filtros)
function listar_hw(mdl)
    tipos = {'Quantizer','QuantizationInterval'; 'ZeroOrderHold','SampleTime'; 'Bias','Bias'; 'UnitDelay','SampleTime'};
    for i = 1:size(tipos,1)
        b = find_system(mdl,'SearchDepth',1,'BlockType',tipos{i,1});
        for j = 1:numel(b)
            try, fprintf('  %-12s %-28s %s = %s\n', tipos{i,1}, strrep(b{j},newline,' '), tipos{i,2}, get_param(b{j},tipos{i,2})); catch, end
        end
    end
    c = find_system(mdl,'SearchDepth',1,'RegExp','on','Name','Simulink-PS Converter');
    for j = 1:numel(c)
        try
            fprintf('  Convertidor  %-28s filtrado = %s, constante de entrada = %s\n', strrep(c{j},newline,' '), ...
                    get_param(c{j},'FilteringAndDerivatives'), get_param(c{j},'InputFilterTimeConstant'));
        catch
        end
    end
    try
        fprintf('  Solver Configuration: constante del filtro automatico = %s\n', get_param([mdl '/Solver Configuration'],'FilteringTimeConstant'));
    catch
    end
    fprintf('  (No modelado: PWM del L298N, zona muerta y holgura de la reductora, ruido de los sensores, caida de tension real del driver.)\n');
end

% Imprime los margenes que da allmargin
function mostrar_margenes(titulo, M)
    fprintf('%s:\n', titulo);
    fprintf('   Margen de ganancia = %s   en %s rad/s\n', mat2str(M.GainMargin,4), mat2str(M.GMFrequency,4));
    fprintf('   (en dB: %s)\n', mat2str(20*log10(M.GainMargin),4));
    fprintf('   Margen de fase     = %s grados   en %s rad/s\n', mat2str(M.PhaseMargin,4), mat2str(M.PMFrequency,4));
    fprintf('   Margen de retardo  = %s s\n', mat2str(M.DelayMargin,4));
    fprintf('   Lazo cerrado estable: %d\n', M.Stable);
end