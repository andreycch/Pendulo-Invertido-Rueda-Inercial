%{
  GRAFICA_ANGULO - angulo medido vs. modelo simulado, en tiempo real
  Laboratorio de Control Automatico EL-5409, TEC

  Lee por el puerto serie los datos que imprime pendulo_final.ino y grafica:
    VERDE  angulo real medido por el AS5600 [grados]
    ROJO   angulo del modelo ideal con el mismo controlador
  No hace falta cambiar nada en el Arduino.

  Modelo (rojo): cada vez que el Arduino engancha el balance, o cuando se
  detecta un golpe, el modelo arranca desde el estado medido y sigue solo con
  el modelo lineal discreto de la planta (Ts = 5 ms) y la misma ley del Arduino
  (u = -1.4*Kx*x, limite de corriente y 24 V). Si el real se cae, el modelo
  sigue; al apagar el control se borra. La diferencia entre las curvas es lo
  que el modelo no incluye: ruido, friccion, cables, zona muerta del motor.

  Uso:
    1. Cargar pendulo_final.ino y CERRAR el monitor serie del Arduino IDE.
    2. Poner en PUERTO el puerto del Arduino (IDE: Herramientas > Puerto).
    3. Correr el script. Con la grafica seleccionada: s arranca, x o espacio apaga.
    4. Al cerrar la grafica se guarda angulo_log.csv (tiempo, medido, modelo).
%}

clear; clc;

PUERTO   = "COM4";      % <-- cambie esto (ej. "COM5" en Windows)
VENTANA  = 10;          % segundos visibles en la grafica

% ======================= 1. MODELO Y CONTROLADOR =======================
% Se cargan de modelo.mat (lo genera informe_1_modelo.m en datos_informe; copiarlo
% junto a este script): Ap, Bp en unidades fisicas, estados [theta; theta_dot; phi_dot],
% y Kx. Si no esta, se usan los mismos valores copiados del documento de la simulacion.
Ts = 0.005;
if isfile("modelo.mat")
    M  = load("modelo.mat", "Ap", "Bp", "Kx");
    sd = c2d(ss(M.Ap, M.Bp, eye(3), 0), Ts, 'zoh');   % mismo metodo que la simulacion
    Ad = sd.A;  Bd = sd.B;  Kx = M.Kx(:).';
    disp("Modelo cargado de modelo.mat (simulacion de MATLAB)");
else
    Ad = [ 1.00127,   0.00500213,  2.83524e-5;
           0.508885,  1.00127,     0.0111921;
          -0.491571, -0.00124528,  0.922035 ];
    Bd = [-7.67e-5; -0.0302775; 0.210916];
    Kx = [-175.412, -12.1184, -0.89621];
    disp("No se encontro modelo.mat: usando los valores del documento de la simulacion");
end
K   = 1.4 * Kx;                    % misma ganancia que el Arduino
KE  = 0.358;  RA = 18.46;  IMAX = 1.3;  VS = 24;   % fem, armadura, corriente y fuente
PASOS = 10;             % el Arduino imprime cada 50 ms = 10 pasos de 5 ms

% Golpes: en balance el brazo se mueve a menos de ~0.5 rad/s; si pasa de
% UMBRAL_VEL es un golpe y el modelo vuelve a arrancar desde el estado medido.
UMBRAL_VEL = 1.5;       % [rad/s] subirlo si marca golpes que no existen
ESPERA     = 1.5;       % [s] sin buscar otro golpe despues de uno

% ======================= 2. CONEXION CON EL ARDUINO =======================
sp = serialport(PUERTO, 115200);
configureTerminator(sp, "LF");
flush(sp);

% ======================= 3. FIGURA =======================
fig = figure('Name', 'Angulo del brazo: medido vs. modelo', 'Color', 'w');
try, theme(fig, "light"); end        % fondo claro aunque MATLAB este en modo oscuro
fig.WindowKeyPressFcn = @(~, ev) enviar(sp, ev.Character);   % teclas s, x, espacio

ax = axes(fig, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', ...
          'GridColor', [0.6 0.6 0.6], 'FontSize', 12);
lineaMed = animatedline(ax, 'Color', [0.2 1 0], 'LineWidth', 2);    % verde chillon
lineaSim = animatedline(ax, 'Color', [0.9 0 0], 'LineWidth', 1.5);  % rojo
grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'Tiempo (s)', 'Color', 'k');
ylabel(ax, '\theta (grados)', 'Color', 'k');
title(ax, 'Posición angular del brazo: medida vs. modelo simulado', 'Color', 'k', 'FontSize', 14);
ylim(ax, [-45 45]);
yline(ax, 0, ':k', 'HandleVisibility', 'off');
legend(ax, {'Medido (AS5600)', 'Modelo simulado'}, 'TextColor', 'k', ...
       'Color', 'w', 'Location', 'northeast');

% ======================= 4. VARIABLES =======================
t = []; ang = []; angSim = [];          % datos que se guardan al final
x = [0; 0; 0];          % estado del modelo
enBalance = false;
simActivo = false;      % el modelo ya arranco al menos una vez
eqSim = 0;              % equilibrio con el que arranco el modelo
tGolpe = -inf;          % momento del ultimo golpe detectado
tBal = 0;               % momento en que engancho el balance
t0 = tic;

% ======================= 5. LECTURA Y GRAFICADO =======================
while isvalid(fig)
    if sp.NumBytesAvailable == 0
        pause(0.005);
        continue;
    end
    renglon = strtrim(readline(sp));
    partes  = split(renglon, char(9));        % columnas separadas por tabulador
    datos   = str2double(partes);

    % Solo los renglones de datos: angulo, vel_brazo, vel_rueda, voltaje, modo, equilibrio
    if numel(datos) ~= 6 || isnan(datos(1))
        disp(renglon);                         % mensajes del Arduino (">> swing-up", etc.)
        continue;
    end
    angMed = datos(1);  thd = datos(2);  wd = datos(3);
    modo   = partes(5); eq  = datos(6);

    tk = toc(t0);

    % --- Modelo simulado ---
    if modo == "APAGADO"
        simActivo = false;  enBalance = false;
        aSim = NaN;
    else
        golpe = false;
        if modo == "BALANCE"
            % Golpe: el brazo real se mueve de pronto mas rapido que en un balance normal
            % (no se revisa en el primer segundo: ahi el brazo todavia viene del swing-up)
            golpe = enBalance && (tk - tBal > 1) && (tk - tGolpe > ESPERA) && abs(thd) > UMBRAL_VEL;
            if golpe
                tGolpe = tk;
                xline(ax, tk, '--', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');   % marca el golpe
            end
            if ~enBalance, tBal = tk; end      % momento del enganche
        end
        if (modo == "BALANCE" && ~enBalance) || golpe
            x = [deg2rad(angMed - eq); thd; wd];   % arranca del estado medido
            eqSim = eq;
            simActivo = true;
        elseif simActivo                       % avanzar 50 ms con la misma ley de control
            for k = 1:PASOS
                u = -K * x;
                u = min(max(u, KE*x(3) - RA*IMAX), KE*x(3) + RA*IMAX);   % limite de corriente
                u = min(max(u, -VS), VS);                                 % saturacion
                x = Ad * x + Bd * u;
            end
        end
        enBalance = (modo == "BALANCE");
        if simActivo, aSim = rad2deg(x(1)) + eqSim; else, aSim = NaN; end
    end

    % --- Graficar ---
    t(end+1) = tk;  ang(end+1) = angMed;  angSim(end+1) = aSim;   %#ok<SAGROW>
    addpoints(lineaMed, tk, angMed);
    addpoints(lineaSim, tk, aSim);
    xlim(ax, [max(0, tk - VENTANA), max(VENTANA, tk)]);
    drawnow limitrate;
end

% ======================= 6. AL CERRAR LA GRAFICA =======================
clear sp;
writematrix([t(:) ang(:) angSim(:)], 'angulo_log.csv');
fprintf('Listo: %d muestras guardadas en angulo_log.csv\n', numel(t));

% Envia al Arduino solo las teclas que entiende
function enviar(sp, tecla)
    if any(tecla == ['s' 'x' ' '])
        write(sp, tecla, "char");
    end
end