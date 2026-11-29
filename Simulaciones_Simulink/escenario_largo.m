%{
  ESCENARIO_LARGO - simulacion de 50 s con swing-up y empujones
  Laboratorio de Control Automatico EL-5409, TEC

  El brazo parte del tope (35 grados), sube con el swing-up, se balancea y
  recibe los empujones definidos en inicio_control (uno cada 10 s desde los
  15 s, de torque creciente). Al final imprime un resumen y grafica el
  angulo, la velocidad de la rueda y el voltaje.

  Correr despues de inicio_control.
%}

% ======================= 1. SIMULAR =======================
mdl = 'Assembly1';  load_system(mdl);
set_param(mdl,'StopTime','50');
q0_junta = q_eq + deg2rad(35);                        % arranca en el tope
out = sim(mdl);

% Senales registradas (cada una puede tener su propio vector de tiempo)
th = rad2deg(out.th_log);  w = out.w_log;  u = out.u_log;
t  = out.tout;
if numel(t) ~= numel(th), t  = linspace(0, out.tout(end), numel(th))'; end
tw = out.tout;
if numel(tw) ~= numel(w), tw = linspace(0, out.tout(end), numel(w))'; end
tu = (0:numel(u)-1)'*Ts;                              % u se registra cada Ts

% ======================= 2. RESUMEN =======================
% Usa t1, t2, lado1 y lado2 de inicio_control (version anterior del bloque de empuje)
vent = @(ti,d) (t >= ti) & (t <= ti + d);             % ventana de d segundos desde ti
i0 = (t > 4) & (t < t1 - 1);                          % balance antes del primer empuje
fprintf('--- Resumen (Vsat = %g V, Imax = %g A) ---\n', Vsat, Imax);
fprintf('Subida inicial: |theta| medio entre 4 s y el primer empuje: %.2f grados\n', mean(abs(th(i0))));
fprintf('Empuje 1 (t = %g s, lado %+d): angulo maximo %.1f grados, |theta| a los 8 s: %.2f grados\n', ...
    t1, lado1, max(abs(th(vent(t1,3)))), abs(th(find(t >= t1+8, 1))));
fprintf('Empuje 2 (t = %g s, lado %+d): angulo maximo %.1f grados, |theta| a los 12 s: %.2f grados\n', ...
    t2, lado2, max(abs(th(vent(t2,3)))), abs(th(find(t >= t2+12, 1))));
fprintf('Angulo final (ultimos 2 s): %.2f grados\n', mean(abs(th(t > t(end)-2))));

% ======================= 3. GRAFICAS =======================
figure('Name','Escenario largo');
subplot(3,1,1);  plot(t, th);    ylabel('\theta [deg]');          grid on;  xline(t1,'r--');  xline(t2,'r--');
subplot(3,1,2);  plot(tw, w);    ylabel('\omega rueda [rad/s]');  grid on;  xline(t1,'r--');  xline(t2,'r--');
subplot(3,1,3);  plot(tu, u);    ylabel('u [V]');  xlabel('t [s]');  grid on;  xline(t1,'r--');  xline(t2,'r--');

q0_junta = q_eq + deg2rad(3);                         % deja la condicion inicial normal (3 grados)