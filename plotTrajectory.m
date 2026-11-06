% Trajektorien plotten
%
% INPUT:
%   qTime            Trajektorie
%   qdTime           Geschwindigkeit
%   qddTime          Beschleunigung
%   tOut             Zeit
%   vellim           Geschwindigkeitsgrenze
%   accellim         Beschleunigungsgrenze
% 
% OUTPUT:
%   Plots
     
function plotTrajectory(qTime, qdTime, qddTime, tOut, vellim, accellim)

    % Position
    figure;

    plot(tOut, rad2deg(qTime(1, :)), 'DisplayName', 'Motor 1');
    hold on;
    plot(tOut, rad2deg(qTime(2, :)), 'DisplayName', 'Motor 2');
    plot(tOut, rad2deg(qTime(3, :)), 'DisplayName', 'Motor 3');
    plot(tOut, rad2deg(qTime(4, :)), 'DisplayName', 'Drehachse');

    grid on;
    xlabel('Zeit [s]');
    ylabel('Winkel [deg]');
    title('Motorposition');
    legend('Location', 'best');
    xlim([tOut(1), tOut(end)]);


    % Geschwindigkeit
    figure;

    plot(tOut, rad2deg(qdTime(1, :)), 'DisplayName', 'Motor 1');
    hold on;
    plot(tOut, rad2deg(qdTime(2, :)), 'DisplayName', 'Motor 2');
    plot(tOut, rad2deg(qdTime(3, :)), 'DisplayName', 'Motor 3');
    plot(tOut, rad2deg(qdTime(4, :)), 'DisplayName', 'Drehachse');

    % Geschwindigkeitsgrenzen
    yline(rad2deg(max(vellim)), 'r--', ...
        'DisplayName', 'Geschwindigkeitsgrenze');
    yline(rad2deg(min(vellim)), 'r--', ...
        'HandleVisibility', 'off');

    grid on;
    xlabel('Zeit [s]');
    ylabel('Geschwindigkeit [deg/s]');
    title('Motorgeschwindigkeit');
    legend('Location', 'best');
    xlim([tOut(1), tOut(end)]);


    % Beschleunigung
    figure;

    plot(tOut, rad2deg(qddTime(1, :)), 'DisplayName', 'Motor 1');
    hold on;
    plot(tOut, rad2deg(qddTime(2, :)), 'DisplayName', 'Motor 2');
    plot(tOut, rad2deg(qddTime(3, :)), 'DisplayName', 'Motor 3');
    plot(tOut, rad2deg(qddTime(4, :)), 'DisplayName', 'Drehachse');

    % Beschleunigungsgrenzen
    yline(rad2deg(max(accellim)), 'r--', ...
        'DisplayName', 'Beschleunigungsgrenze');
    yline(rad2deg(min(accellim)), 'r--', ...
        'HandleVisibility', 'off');

    grid on;
    xlabel('Zeit [s]');
    ylabel('Beschleunigung [deg/s^2]');
    title('Motorbeschleunigung');
    legend('Location', 'best');
    xlim([tOut(1), tOut(end)]);

end
