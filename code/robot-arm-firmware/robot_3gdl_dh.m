%% ROBOT 3 GDL (antropomorfico) - DH estandar + Cinematica Directa/Inversa
% Requiere: Robotics Toolbox de Peter Corke (RTB 9 o 10), MATLAB R2017b+
%
% Convencion de angulos (con estos DH):
%   q1 base   : giro libre, vuelta completa [-180, 180]
%   q2 hombro : 90 deg = brazo VERTICAL  -> rango [30, 150]
%   q3 codo   :  0 deg = antebrazo alineado con el brazo (vertical) -> [-80, 80]
%   HOME = [0 90 0] (robot totalmente vertical)
%
% PROTECCION: si cualquier articulacion se pasa de su rango (+ margen) durante
% un movimiento, se APAGAN TODOS LOS MOTORES al instante. Para volver a moverse
% hay que hacer reset ('r').
clear; clc; close all;

%% 1) PARAMETROS DH  [theta d a alpha]
a2 = 0.28246; a3 = 0.27909; d1 = 0.05075;

L(1) = Link('d', d1, 'a', 0,  'alpha', pi/2, 'standard');
L(2) = Link('d', 0,  'a', a2, 'alpha', 0,    'standard');
L(3) = Link('d', 0,  'a', a3, 'alpha', 0,    'standard');

% Limites articulares reales
L(1).qlim = deg2rad([-180 180]);   % base: vuelta completa
L(2).qlim = deg2rad([  24 156]);   % hombro (90 = vertical)
L(3).qlim = deg2rad([ -86  86]);   % codo   (0 = alineado)

R = SerialLink(L, 'name', 'Robot3GDL');
geo.a2 = a2; geo.d1 = d1; geo.a3 = a3;
qlim = R.qlim;

% ---- Parametros de seguridad / suavidad (AJUSTAR a tus motores) ----
seg.vmax   = deg2rad([20 10 25]);  % velocidad maxima [rad/s] (igual que el firmware)
seg.amax   = deg2rad([40 20 50]);  % aceleracion maxima [rad/s^2]
seg.Tmin   = 6.0;                  % duracion minima de cualquier movimiento [s] (= T_MIN_MOV del firmware)
seg.dt     = 0.02;                 % periodo de muestreo de la trayectoria [s] (50 Hz)
seg.zmin   = 0.01;                 % altura minima permitida del efector (piso) [m]
seg.margen = deg2rad(2);           % tolerancia antes de apagar motores (igual que el firmware)

q_home = deg2rad([0 90 0]);
WS = [-0.7 0.7 -0.7 0.7 -0.1 0.8];
nombresJ = {'BASE','HOMBRO','CODO'};

disp(R);

%% 2) PRUEBA 1: CINEMATICA DIRECTA (toolbox vs. formula analitica)
fprintf('\n===== PRUEBA 1: Cinematica directa =====\n');
q_test = deg2rad([30 60 -30]);
p_tb  = posicionTB(R, q_test);
p_ana = fk_analitica(q_test, geo);
fprintf('q = [%7.2f %7.2f %7.2f] deg\n', rad2deg(q_test));
fprintf('Toolbox  : X=%.5f  Y=%.5f  Z=%.5f\n', p_tb);
fprintf('Analitica: X=%.5f  Y=%.5f  Z=%.5f\n', p_ana);
fprintf('Error    : %.2e m\n', norm(p_tb - p_ana));

p_home = fk_analitica(q_home, geo);
fprintf('HOME [0 90 0] -> X=%.4f Y=%.4f Z=%.4f (esperado Z = d1+a2+a3 = %.4f)\n', ...
        p_home, d1+a2+a3);

figure('Name','Prueba FK');
R.plot(q_test, 'workspace', WS);
title('Prueba cinematica directa');

%% 3) PRUEBA 2: CINEMATICA INVERSA (ida y vuelta dentro de los limites)
fprintf('\n===== PRUEBA 2: IK -> FK (ida y vuelta) =====\n');
N = 300; errMax = 0; fallos = 0; noEncontrada = 0;
for k = 1:N
    q  = qlim(:,1)' + rand(1,3).*(qlim(:,2)-qlim(:,1))';
    p  = fk_analitica(q, geo);
    [qs, ok] = ik_analitica(p, geo);
    if ~ok, fallos = fallos + 1; continue; end
    for s = 1:size(qs,1)                       % todas las soluciones deben llegar a p
        errMax = max(errMax, norm(posicionTB(R, qs(s,:)) - p));
    end
    if min(vecnorm(angdiff(qs, q), 2, 2)) > 1e-6   % la q original debe estar entre ellas
        noEncontrada = noEncontrada + 1;
    end
end
fprintf('%d puntos, %d fallos, %d sin q original, error max = %.2e m\n', ...
        N, fallos, noEncontrada, errMax);
if errMax < 1e-9 && fallos == 0 && noEncontrada == 0
    fprintf('>> IK analitica VERIFICADA\n');
else
    fprintf('>> REVISAR la IK\n');
end

%% 4) PRUEBA 3: APAGADO DE MOTORES POR LIMITE (automatica)
fprintf('\n===== PRUEBA 3: Apagado automatico por limite =====\n');
% Se fuerza a proposito un movimiento del hombro hasta 166 deg (limite 156),
% SALTANDOSE el planificador, para comprobar que el monitor corta a tiempo.
q_ini = q_home;
q_mal = deg2rad([0 166 0]);
[~, ~, qt] = trayectoriaSegura(q_ini, q_mal, seg);
[kf, jf] = monitorLimites(qt, qlim, seg.margen);
if ~isempty(kf)
    fprintf('Corte en la muestra %d de %d: %s = %.2f deg (max %.0f + margen %.0f)\n', ...
            kf, size(qt,1), nombresJ{jf}, rad2deg(qt(kf,jf)), ...
            rad2deg(qlim(jf,2)), rad2deg(seg.margen));
    ultimaOK = qt(kf-1,:);
    if all(ultimaOK(:) >= qlim(:,1) - seg.margen & ultimaOK(:) <= qlim(:,2) + seg.margen)
        fprintf('>> PROTECCION VERIFICADA (se corto antes de seguir saliendose)\n');
    end
else
    fprintf('>> ERROR: el monitor NO detecto la salida de rango\n');
end
% Y un movimiento normal NO debe disparar el apagado:
[~, ~, qt] = trayectoriaSegura(q_home, deg2rad([45 60 -40]), seg);
if isempty(monitorLimites(qt, qlim, seg.margen))
    fprintf('>> Movimiento normal: sin falsas alarmas\n');
else
    fprintf('>> ERROR: falsa alarma en un movimiento valido\n');
end

%% 5) IR A UN PUNTO X Y Z (interactivo, movimiento suave + proteccion)
fprintf('\n===== IR A UN PUNTO X Y Z =====\n');
% Con el codo limitado, la distancia minima hombro-efector crece:
q3max = max(abs(qlim(3,:)));
dmin  = sqrt(a2^2 + a3^2 + 2*a2*a3*cos(q3max));
fprintf('Alcance desde el hombro (0,0,%.4f): de %.3f a %.3f m (codo +-%.0f deg)\n', ...
        d1, dmin, a2+a3, rad2deg(q3max));
fprintf('  -> el punto debe cumplir  %.3f <= sqrt(X^2+Y^2+(Z-%.4f)^2) <= %.3f  y Z >= %.3f\n', ...
        dmin, d1, a2+a3, seg.zmin);
fprintf('  Ejemplos validos: [0.35 0.1 0.40]  [0 0.3 0.45]  [-0.2 -0.3 0.35]\n');
fprintf('Comandos:  [X Y Z]  -> ir al punto (metros)\n');
fprintf('           h        -> ir a HOME (vertical)\n');
fprintf('           p        -> PRUEBA de paro (fuerza al hombro a salirse del rango)\n');
fprintf('           r        -> reset tras un apagado (vuelve lento al rango)\n');
fprintf('           Enter    -> salir\n');

q_actual   = q_home;
motores_on = true;
figR = figure('Name','Ir a XYZ');
R.plot(q_actual, 'workspace', WS);
hold on;
hTxt = title('MOTORES ENCENDIDOS', 'Color', [0 0.5 0]);

while true
    if motores_on, pr = '\n[ON ] comando: '; else, pr = '\n[OFF] MOTORES APAGADOS - escribe r para reset: '; end
    entrada = strtrim(input(pr, 's'));
    if isempty(entrada), break; end

    % ---------- RESET ----------
    if strcmpi(entrada, 'r')
        if motores_on, fprintf('Los motores ya estan encendidos.\n'); continue; end
        q_dentro = min(max(q_actual, qlim(:,1)'), qlim(:,2)');
        if any(abs(q_dentro - q_actual) > 1e-9)
            fprintf('Regresando LENTO al rango: [%.2f %.2f %.2f] -> [%.2f %.2f %.2f] deg\n', ...
                    rad2deg(q_actual), rad2deg(q_dentro));
            segLento = seg; segLento.vmax = seg.vmax/4; segLento.amax = seg.amax/4;
            [~, ~, qt] = trayectoriaSegura(q_actual, q_dentro, segLento);
            figure(figR);
            for k = 1:size(qt,1), R.animate(qt(k,:)); pause(seg.dt); end
            q_actual = q_dentro;
        end
        motores_on = true;
        encenderMotores();
        set(hTxt, 'String', 'MOTORES ENCENDIDOS', 'Color', [0 0.5 0]);
        continue;
    end

    if ~motores_on
        fprintf('Comando ignorado: los motores estan APAGADOS. Usa r.\n'); continue;
    end

    % ---------- ELEGIR DESTINO ----------
    forzado = false;
    if strcmpi(entrada, 'h')
        q_dest = q_home;
        p_obj  = fk_analitica(q_home, geo);

    elseif strcmpi(entrada, 'p')
        % Movimiento INSEGURO a proposito para probar la proteccion
        q_dest = q_actual; q_dest(2) = qlim(2,2) + deg2rad(15);
        p_obj  = fk_analitica(q_dest, geo);
        forzado = true;
        fprintf('PRUEBA: llevando el hombro a %.0f deg (limite %.0f)...\n', ...
                rad2deg(q_dest(2)), rad2deg(qlim(2,2)));

    else
        p_obj = str2num(entrada); %#ok<ST2NM>
        if numel(p_obj) ~= 3
            fprintf('Debes ingresar 3 valores, ej: [0.3 0.1 0.35]\n'); continue;
        end
        p_obj = p_obj(:)';
        if p_obj(3) < seg.zmin
            fprintf('RECHAZADO: Z=%.3f esta por debajo del piso (%.3f)\n', p_obj(3), seg.zmin);
            continue;
        end

        [qs, ok, msg] = ik_analitica(p_obj, geo);
        if ~ok, fprintf('NO alcanzable: %s\n', msg); continue; end

        validas = all(qs >= qlim(:,1)' - 1e-9 & qs <= qlim(:,2)' + 1e-9, 2);
        nombres = {'frente/codo arriba','frente/codo abajo', ...
                   'atras/codo arriba', 'atras/codo abajo'};
        for s = 1:size(qs,1)
            est = 'OK'; if ~validas(s), est = 'FUERA DE LIMITES'; end
            fprintf('  Sol %d (%-18s): q = [%8.2f %8.2f %8.2f] deg -> %s\n', ...
                    s, nombres{s}, rad2deg(qs(s,:)), est);
        end
        if ~any(validas)
            fprintf('Ninguna solucion respeta los limites articulares.\n'); continue;
        end

        % La solucion valida que tarda MENOS (la base no se envuelve: no tuerce cables)
        cand = find(validas); Tc = zeros(size(cand));
        for i = 1:numel(cand), Tc(i) = duracionSegura(q_actual, qs(cand(i),:), seg); end
        [~, i] = min(Tc);
        q_dest = qs(cand(i), :);
        fprintf('Elegida: Sol %d (%s)\n', cand(i), nombres{cand(i)});
    end

    % ---------- TRAYECTORIA SUAVE (quintica: vel y acel = 0 en los extremos)
    [T, t, qt, qdt, qddt] = trayectoriaSegura(q_actual, q_dest, seg);

    % ---------- Chequeos ANTES de mover (se saltan solo en la prueba 'p')
    if ~forzado
        zt = zeros(size(t));
        for k = 1:numel(t), pk = fk_analitica(qt(k,:), geo); zt(k) = pk(3); end
        if min(zt) < seg.zmin
            fprintf('RECHAZADO: la trayectoria baja a Z=%.3f (< piso)\n', min(zt)); continue;
        end
        if any(any(qt < qlim(:,1)' - 1e-9 | qt > qlim(:,2)' + 1e-9))
            fprintf('RECHAZADO: la trayectoria sale de los limites\n'); continue;
        end
        p_ver = posicionTB(R, q_dest);
        fprintf('Destino q = [%.2f %.2f %.2f] deg | FK: X=%.4f Y=%.4f Z=%.4f | err = %.1e m\n', ...
                rad2deg(q_dest), p_ver, norm(p_ver - p_obj));
        fprintf('Duracion %.2f s | vel pico [deg/s] = [%.1f %.1f %.1f] | acel pico = [%.1f %.1f %.1f]\n', ...
                T, rad2deg(max(abs(qdt))), rad2deg(max(abs(qddt))));
        plot3(p_obj(1), p_obj(2), p_obj(3), 'r*', 'MarkerSize', 12);
    end

    % ---------- EJECUCION con MONITOR DE LIMITES en cada muestra
    figure(figR);
    kFin = numel(t);
    for k = 1:numel(t)
        q_med = qt(k,:);               % en el robot real: posicion leida de los encoders
        j = fueraDeRango(q_med, qlim, seg.margen);
        if j > 0
            apagarMotores();
            motores_on = false;
            kFin = k;
            fprintf(2, '\n!!! PARO: %s = %.2f deg fuera de [%.0f, %.0f] (+-%.0f margen)\n', ...
                    nombresJ{j}, rad2deg(q_med(j)), rad2deg(qlim(j,:)), rad2deg(seg.margen));
            fprintf(2, '!!! TODOS LOS MOTORES APAGADOS en t = %.2f s\n', t(k));
            set(hTxt, 'String', sprintf('MOTORES APAGADOS - %s fuera de rango', nombresJ{j}), ...
                'Color', [0.8 0 0]);
            break;
        end
        enviarMotores(q_med);          % en el robot real: enviar consigna al ESP32
        R.animate(q_med);
        pause(seg.dt);
    end
    q_actual = qt(kFin,:);             % el brazo queda donde se apago

    % ---------- Perfiles articulares del movimiento
    figure(100); clf;
    lbl = {'Base','Hombro','Codo'};
    subplot(3,1,1); plot(t(1:kFin), rad2deg(qt(1:kFin,:))); grid on; hold on;
    yline(rad2deg(qlim(2,2)), 'r--', 'max hombro');
    ylabel('q [deg]'); legend(lbl, 'Location', 'best');
    if motores_on, title('Perfil del ultimo movimiento');
    else, title('Perfil del ultimo movimiento (CORTADO por paro)', 'Color', [0.8 0 0]); end
    subplot(3,1,2); plot(t(1:kFin), rad2deg(qdt(1:kFin,:)));  grid on; ylabel('qd [deg/s]');
    subplot(3,1,3); plot(t(1:kFin), rad2deg(qddt(1:kFin,:))); grid on; ylabel('qdd [deg/s^2]'); xlabel('t [s]');
    figure(figR);
end
if motores_on, apagarMotores(); end
fprintf('Fin.\n');

%% ===================== FUNCIONES LOCALES =====================

function p = posicionTB(R, q)
% Posicion del efector con el toolbox (compatible RTB9 y RTB10)
    T = R.fkine(q);
    if isa(T, 'SE3'), p = T.t(:)'; else, p = T(1:3,4)'; end
end

function p = fk_analitica(q, g)
% Cinematica directa cerrada
    r = g.a2*cos(q(2)) + g.a3*cos(q(2)+q(3));
    p = [cos(q(1))*r, sin(q(1))*r, g.d1 + g.a2*sin(q(2)) + g.a3*sin(q(2)+q(3))];
end

function [qs, ok, msg] = ik_analitica(p, g)
% Cinematica inversa geometrica. Devuelve hasta 4 soluciones (filas), en rad:
%   1) frente / codo arriba   2) frente / codo abajo
%   3) atras  / codo arriba   4) atras  / codo abajo   (base girada 180 deg)
    x = p(1); y = p(2); z = p(3);
    qs = []; ok = false; msg = '';

    r = hypot(x, y);      % distancia horizontal al eje de la base
    s = z - g.d1;         % altura respecto al hombro

    D = (r^2 + s^2 - g.a2^2 - g.a3^2) / (2*g.a2*g.a3);   % = cos(q3)
    if D > 1 + 1e-12
        msg = sprintf('muy lejos (dist. al hombro %.4f > %.4f)', hypot(r,s), g.a2+g.a3); return;
    elseif D < -1 - 1e-12
        msg = sprintf('muy cerca (dist. al hombro %.4f < %.4f)', hypot(r,s), abs(g.a2-g.a3)); return;
    end
    D  = max(min(D, 1), -1);
    sq = sqrt(1 - D^2);

    if r < 1e-9, q1 = 0; else, q1 = atan2(y, x); end   % sobre el eje: q1 libre

    sols = zeros(4,3); n = 0;
    for lado = [1 -1]                 % 1 = frente (r>0), -1 = atras (base +180)
        rr = lado*r;
        q1s = q1 + (lado < 0)*pi;
        for q3 = [atan2(-sq, D), atan2(sq, D)]        % codo arriba / abajo
            q2 = atan2(s, rr) - atan2(g.a3*sin(q3), g.a2 + g.a3*cos(q3));
            n = n + 1; sols(n,:) = [q1s q2 q3];
        end
    end
    qs = atan2(sin(sols), cos(sols));   % normalizar a [-pi, pi]
    ok = true;
end

function T = duracionSegura(q0, q1, seg)
% Duracion minima para que el polinomio quintico respete vmax y amax.
% Quintico: vel pico = 1.875*dq/T ; acel pico = 5.7735*dq/T^2
    dq = abs(q1 - q0);
    Tv = 1.875  * dq ./ seg.vmax;
    Ta = sqrt(5.7735 * dq ./ seg.amax);
    T  = max([Tv, Ta, seg.Tmin]);
end

function [T, t, q, qd, qdd] = trayectoriaSegura(q0, q1, seg)
% Trayectoria quintica sincronizada (todas las articulaciones llegan a la vez)
    T = duracionSegura(q0, q1, seg);
    T = ceil(T/seg.dt)*seg.dt;
    t = (0:seg.dt:T)';
    [q, qd, qdd] = jtraj(q0, q1, t);
end

function j = fueraDeRango(q, qlim, margen)
% 0 si todo esta bien; si no, el indice de la primera junta fuera de rango
    j = find(q(:) < qlim(:,1) - margen | q(:) > qlim(:,2) + margen, 1);
    if isempty(j), j = 0; end
end

function [k, j] = monitorLimites(qt, qlim, margen)
% Primera muestra k (y junta j) en que la trayectoria sale del rango; [] si nunca
    k = []; j = [];
    for i = 1:size(qt,1)
        jj = fueraDeRango(qt(i,:), qlim, margen);
        if jj > 0, k = i; j = jj; return; end
    end
end

% ---------- Interfaz con el robot real (por ahora solo simulacion) ----------
function enviarMotores(q) %#ok<INUSD>
% Aqui va el envio de la consigna articular al ESP32 (Modbus TCP / red).
end

function apagarMotores()
% Aqui va la orden de apagar/deshabilitar TODOS los motores en el ESP32.
    fprintf(2, '[SIM] apagarMotores()\n');
end

function encenderMotores()
% Aqui va la orden de reset de falla + habilitar motores en el ESP32.
    fprintf('[SIM] encenderMotores()\n');
end

function d = angdiff(a, b)
% Diferencia angular envuelta a [-pi, pi]
    d = atan2(sin(a - b), cos(a - b));
end
