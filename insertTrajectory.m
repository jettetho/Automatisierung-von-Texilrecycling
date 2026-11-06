% Funktion, welche an einer bestimmten Stelle Trajektorienwerte dupliziert
% und den Zeitvektor anpasst
%
% INPUT:
%   t           Zeitvektor
%   motor1      Trajektorie Motor1
%   motor2      Trajektorie Motor2
%   motor3      Trajektorie Motor3
%   drehachse   Trajektorie Drehachse
%   insertTime  Einfügezeit
%   T           Endzeit
%
% OUTPUT
%   tNew            neuer Zeitvektor
%   motor1New       neue Trajektorie Motor1
%   motor2New       neue Trajektorie Motor2
%   motor3New       neue Trajektorie Motor3
%   drehachseNew    neue Trajektorie Drehachse

function [tNew, motor1New, motor2New, motor3New, drehachseNew] = insertTrajectory(t, motor1, motor2, motor3, drehachse, insertTime, T)

    % Zeitauflösung bestimmen
    dt = t(2) - t(1);

    % Index der Einfügeposition finden
    [~, idx] = min(abs(t - insertTime));

    % Anzahl zu kopierende Werte
    nValues = round((T - insertTime) / dt);

    % Kopierende Trajektorienwerte so viele, wie nValues
    copiedValuesMotor1 = repmat(motor1(idx), nValues, 1);
    copiedValuesMotor2 = repmat(motor2(idx), nValues, 1);
    copiedValuesMotor3 = repmat(motor3(idx), nValues, 1);
    copiedValuesDrehachse = repmat(drehachse(idx), nValues, 1);

    % Zeit und Trajektorie aufteilen
    t_before = t(1:idx-1);
    t_after  = t(idx:end);

    % Werte vorher und nachher
    motor1Before = motor1(1:idx-1);
    motor1After  = motor1(idx:end);
    motor2Before = motor2(1:idx-1);
    motor2After  = motor2(idx:end);
    motor3Before = motor3(1:idx-1);
    motor3After  = motor3(idx:end);
    drehachseBefore = drehachse(1:idx-1);
    drehachseAfter  = drehachse(idx:end);


    % Neue Zeitwerte für den eingefügten Abschnitt
    t_insert = t(idx) + (0:nValues-1)' * dt;

    % Zeit nach der Einfügestelle nach hinten verschieben
    t_after = t_after + nValues * dt;

    % Zusammensetzen
    tNew = [t_before; t_insert; t_after];

    motor1New = [motor1Before; copiedValuesMotor1; motor1After];
    motor2New = [motor2Before; copiedValuesMotor2; motor2After];
    motor3New = [motor3Before; copiedValuesMotor3; motor3After];
    drehachseNew = [drehachseBefore; copiedValuesDrehachse; drehachseAfter];

end
