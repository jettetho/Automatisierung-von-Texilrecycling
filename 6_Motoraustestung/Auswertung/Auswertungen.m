%% erstellt aus den gemessenen Daten ein Bodediagramm


%clear;
%close all;
%clc;

%% 1. Daten einlesen

data = readtable('motion_log_Pos_LogChirp_Traegheit.csv');
data_mit = readtable("motion_log_MIT_Kp75_Kd3_Traegheit.csv");

Time = data.Time_s;
Time_mit = data_mit.Time_s;

% Eingang: Sollpositionen
u = data.Desired_1;
u_mit = data_mit.Desired_1;

% Ausgang: Gemessene Positionen
y = data.Position_1;
y_mit = data_mit.Position_1;

M = data.Torque_1;
M_mit = data_mit.Torque_1;

%% 2. Messpositionen auf -pi bis +pi mappen

y = mod(y + pi, 2*pi) - pi;
y_mit = mod(y_mit + pi, 2*pi) - pi;


%% 3. Abtastfrequenz bestimmen

Ts = mean(diff(Time));
Ts_mit = mean(diff(Time_mit));

Fs = 1/Ts;
Fs_mit = 1/Ts_mit;

fprintf('Sampling time: %.6f, %.6f s\n', Ts, Ts_mit);
fprintf('Sampling frequency: %.2f, %.2f Hz\n', Fs, Fs_mit);

%% 4. Eingang und Ausgang darstellen

figure(1);

subplot(3,1,1);
plot(Time, u);
grid on;
ylabel('Sollposition [rad]');
title('Positionsvorgabemodus: Eingangssignal');

subplot(3,1,2);
plot(Time, y);
grid on;
xlabel('Time [s]');
ylabel('Messposition [rad]');
title('Ausgangssignal');

subplot(3,1,3);
plot(Time, M);
grid on;
xlabel('Time [s]');
ylabel('Torque [Nm]');
title('Moment');


figure(2);

subplot(3,1,1);
plot(Time_mit, u_mit);
grid on;
ylabel('Sollposition [rad]');
title('MIT-Mode: Eingangssignal');

subplot(3,1,2);
plot(Time_mit, y_mit);
grid on;
xlabel('Time [s]');
ylabel('Messposition [rad]');
title('Ausgangssignal');

subplot(3,1,3);
plot(Time_mit, M_mit);
grid on;
xlabel('Time [s]');
ylabel('Torque [Nm]');
title('Moment');

%% 5. Daten vorbereiten

% Mittelwert und linearen Trend entfernen
u = detrend(u);
y = detrend(y);

%% 6. Frequenzgang berechnen

% Pos_CL
[h, f] = tfestimate(u, y, 2^14, [], [], Fs);
H_pos = frd(h,f*2*pi);

[h, f] = tfestimate(u_mit, y_mit, 2^14, [], [], Fs_mit);
H_mit = frd(h,f*2*pi);

% Regler
[e, f1] = tfestimate(u-y, M, 2^14, [], [], Fs);
E_pos = frd(e,f1*2*pi);

[e, f1] = tfestimate(u_mit-y_mit, M_mit, 2^14, [], [], Fs_mit);
E_mit = frd(e,f1*2*pi);

%% 7. Bode-Diagramm darstellen

opt = bodeoptions;
opt.Phasewrapping = 'on'; opt.Grid = 'on'; opt.FreqUnits = 'Hz';
opt.Title.FontSize = 14;
opt.Title.FontWeight = 'bold';
opt.XLabel.FontSize = 10; opt.YLabel.FontSize = 10;


figure(3);
bode(H_pos, H_mit, 2*pi*f,opt);
xlim([0.1 50])
title('ClosedLoop-Position');
legend('Positionsvorgabe', 'MIT-Mode', location='best', fontsize =10)
grid on

figure(4);
bode(E_pos, E_mit, 2*pi*f1,opt);
xlim([0.1 50])
title('Regler');
legend('Positionsvorgabe', 'MIT-Mode', location='best', fontsize =10)
grid on


%% Sinus 1 rad 3 Hz

data_p = readtable("motion_log_sinus_3Hz_Pos.csv");

Time_p = data_p.Time_s;

% Eingang: Sollposition
u_p = data_p.Desired_1;

% Ausgang: Gemessene Position
y_p = data_p.Position_1;


data_m = readtable("motion_log_sinus_3Hz_MIT.csv");

Time_m = data_m.Time_s;

% Eingang: Sollposition
u_m = data_m.Desired_1;

% Ausgang: Gemessene Position
y_m = data_m.Position_1;


%% Messpositionen auf -pi bis +pi mappen
y_p = mod(y_p + pi, 2*pi) - pi;
y_m = mod(y_m + pi, 2*pi) - pi;

%% Plotten
figure(5);

subplot(2,1,1);
plot(Time_p, u_p, Time_p, y_p);
grid on;
ylabel('Position [rad]');
legend('Sollposition', 'Istposition', location='best', fontsize =10)
xlim([3 4])
title('Positionsvorgabe');

subplot(2,1,2);
plot(Time_m, u_m, Time_m, y_m);
grid on;
xlabel('Time [s]');
ylabel('Position [rad]');
legend('Sollposition', 'Istposition', location='best', fontsize =10)
xlim([3 4])
title('MIT-Mode');

%% Trajektorie

data_t = readtable("motion_log_Trajektorie_MIT.csv");

Time_t = data_t.Time_s;

% Eingang: Sollposition
u_t = data_t.Desired_1;

% Ausgang: Gemessene Position
y_t = data_t.Position_1;


%% Messpositionen auf -pi bis +pi mappen
y_t = mod(y_t + pi, 2*pi) - pi;


%% Plotten

figure(6)

subplot(2,1,1)
plot(Time_t, u_t, Time_t, y_t);
grid on;
ylabel('Position [rad]');
legend('Sollposition', 'Istposition', location='best', fontsize =10)
xlim([0 4.5])
title('Trajektorie');

subplot(2,1,2);
plot(Time_t, y_t - u_t);
grid on;
xlabel('Time [s]');
ylabel('Position [rad]');
legend('Abweichung', location='best', fontsize =10)
xlim([0 4.5])
title('Abweichung Soll / Ist');