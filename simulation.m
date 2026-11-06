% Funktion, welche die Werte für die Simscape-Simulation bereitstellt
%
% INPUT:
%   q           Motorwinkeltrajektorie
%   t           Zeitvektor
%
% OUTPUT:
%   motor1      Motorwinkeltrajektorie 1
%   motor2      Motorwinkeltrajektorie 2
%   motor3      Motorwinkeltrajektorie 3
%   drehachse   Motordrehwinkeltrajektorie
%   T           Zeitvektor

function [motor1, motor2, motor3, drehachse, T] = simulation(q, t)
    
    motor1 = q(1, :)';
    motor2 = q(2, :)';
    motor3 = q(3, :)';
    drehachse = q(4, :)';
    T = t';

end