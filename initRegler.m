% Funktion, welche alle Regler auslegt
%
% INPUT:
%   mot             richtiger Motor und Reglerparameter auswählen
%   debug           Debug, falls Diagramme gewünscht
%
% OUTPUT:
%   regler          alle Regler
%   motormodell     motormodell des Motors und der Last
%   motordata       Motordaten


%% Nicht fertig, Fragen!!

function [regler, motormodell, motordata] = initRegler(mot, debug)
    
    regler.Ts = 1/4000;     % Ts für Zero-Order-Hold
    JLast = 120000e-7;      % Lastträgheit

    s = tf('s');

    if mot == "EC-90"
        motordata = initMotordata(mot);
        geardata = initGear(mot);
    
        % Motormodell
        motormodell.motormodell = motordata.km / ((motordata.J + JLast / geardata.i^2)* s*s);
        tau_ableit = 1/4000;
        G_ableit = tf([1 0],[tau_ableit 1]);
    
        % Induktivität Motor
        motormodell.LRGlied = 1 / (motordata.L * s + motordata.R);
    
        % Stromregler
        regler.TnS = 0.0005;       % Nachstellzeit Stromregler
        regler.kpS = 1.10;         % Verstärkung Stromregler
        regler.strom = regler.kpS * (regler.TnS * s + 1) / (regler.TnS * s);
    
        % Geschwindigkeitsregler
        regler.TnV = 0.005;        % Nachstellzeit Geschwindigkeitsregler
        regler.kpV = 4.184;        % Verstärkung Geschwindigkeitsregler
        regler.geschwindigkeit = regler.kpV * (regler.TnV * s + 1) / (regler.TnV * s);
    
        % Positionsregler
        regler.kv = 195;             % Verstärkung Positionsregler
        regler.position = regler.kv;
        
        % Motor
        GMOL = motormodell.LRGlied;
        GM = feedback(GMOL, motormodell.motormodell);
    
        % gesamte ÜTF
        GOLS = regler.strom * motormodell.LRGlied;
        GS = feedback(GOLS, 1);
    
        GOLV = regler.geschwindigkeit * GS * motormodell.motormodell*G_ableit;
        GV = feedback(GOLV, 1);
    
        GOL = GV * regler.position * 1/G_ableit;
        G = feedback(GOL, 1);

    elseif mot == "Cubemars"
        motordata = initMotordata(mot);
        geardata = initGear(mot);

        % Motormodell
        motormodell.motormodell = motordata.km / ((motordata.J + JLast / geardata.i^2)* s*s);
        tau_ableit = 1/4000;
        G_ableit = tf([1 0],[tau_ableit 1]);
    
        % Induktivität Motor
        motormodell.LRGlied = 1 / (motordata.L * s + motordata.R);
    
        % Stromregler
        regler.TnS = 0.0005;       % Nachstellzeit Stromregler
        regler.kpS = 3.18;         % Verstärkung Stromregler
        regler.strom = regler.kpS * (regler.TnS * s + 1) / (regler.TnS * s);
    
        % Geschwindigkeitsregler
        regler.TnV = 0.005;        % Nachstellzeit Geschwindigkeitsregler
        regler.kpV = 0.396;        % Verstärkung Geschwindigkeitsregler
        regler.geschwindigkeit = regler.kpV * (regler.TnV * s + 1) / (regler.TnV * s);
    
        % Positionsregler
        regler.kv = 278;             % Verstärkung Positionsregler
        regler.position = regler.kv;
        
        % Motor
        GMOL = motormodell.LRGlied;
        GM = feedback(GMOL, motormodell.motormodell);
    
        % gesamte ÜTF
        GOLS = regler.strom * motormodell.LRGlied;
        GS = feedback(GOLS, 1);
    
        GOLV = regler.geschwindigkeit * GS * motormodell.motormodell*G_ableit;
        GV = feedback(GOLV, 1);
    
        GOL = GV * regler.position * 1/G_ableit;
        G = feedback(GOL, 1);


    end

    % Bodeplots
    if debug
        figure(1)
        options = bodeoptions;
        options.PhaseWrapping = 'on';
        bode(G, options);
        figure(2)
        bode(GOL, options);
        figure(3)
        margin(GOL);
        figure(4)
        step(G);
    end

end


% [aa,bb,cc,dd]=linmod(bdroot);s1=minreal(ss(aa,bb,cc,dd));
% bode(s1);
% grid;
