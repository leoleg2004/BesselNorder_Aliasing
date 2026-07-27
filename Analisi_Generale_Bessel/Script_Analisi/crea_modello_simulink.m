%% Script per la Generazione Automatica del Modello Simulink (F16 MIMO e Filtri)
% Questo script costruisce automaticamente un modello Simulink per mostrare
% l'impatto dell'aliasing e il compromesso (ritardo vs pulizia) di due
% gradi diversi del filtro di Bessel sulle 4 variabili di stato dell'F16.

clc; clear; close all;

% Aggiunta percorsi relativi alle dipendenze spostate
addpath(fullfile(pwd, '../../funzioni_mpc'));
addpath(fullfile(pwd, '../Funzioni'));
modelName = 'Demo_Aliasing_Bessel_MIMO';

if bdIsLoaded(modelName), close_system(modelName, 0); end
new_system(modelName); open_system(modelName);

%% 1. Dati F16 e Parametri Modello
dataFile = '/Users/leonardoleggeri/Desktop/PROGETTI/Automazione/AutomationF16/Code/Studio_MIMO/F16MIMO/Dati_Mat/Dati_da_usare.mat';
load(dataFile, 'sys_long');
n_stati = size(sys_long.A, 1);
n_ingressi = size(sys_long.B, 2);

set_param(modelName, 'StopTime', '3');
set_param(modelName, 'Solver', 'VariableStepAuto');

%% 2. Sorgenti: Comando e Rumore Sensoriale
% Comando Elevatore (Gradino unitario)
add_block('simulink/Sources/Step', [modelName '/Comando Elevatore'], 'Position', [20, 150, 50, 180]);
set_param([modelName '/Comando Elevatore'], 'Time', '0', 'After', '1');

% Mux per gli ingressi dell'aereo (sys_long richiede 5 ingressi)
add_block('simulink/Commonly Used Blocks/Mux', [modelName '/Mux_Ingressi'], 'Position', [100, 100, 105, 200]);
set_param([modelName '/Mux_Ingressi'], 'Inputs', num2str(n_ingressi));

% Gli altri ingressi li forziamo a zero (Ground)
add_block('simulink/Sources/Ground', [modelName '/GND'], 'Position', [20, 220, 50, 250]);

% Cablaggio Ingressi Fisici dell'F16:
% 1=Thrust(GND), 2=Elevator(Step), 3=LE_flap(GND), 4=Dist_x(GND), 5=Dist_z(GND)
add_line(modelName, 'GND/1', 'Mux_Ingressi/1', 'autorouting', 'on');
add_line(modelName, 'Comando Elevatore/1', 'Mux_Ingressi/2', 'autorouting', 'on');
for i=3:n_ingressi
    add_line(modelName, 'GND/1', ['Mux_Ingressi/' num2str(i)], 'autorouting', 'on');
end

% Rumore ad Alta Frequenza (Vibrazione 22 Hz)
add_block('simulink/Sources/Sine Wave', [modelName '/Rumore (22 Hz)'], 'Position', [150, 250, 180, 280]);
% Impostiamo un'ampiezza di rumore customizzata vettoriale per i 4 stati (Theta, q, U, W)
set_param([modelName '/Rumore (22 Hz)'], 'Frequency', '2*pi*22', 'Amplitude', '[0.02 0.05 2 2]');

%% 3. Dinamica Vera dell'Aereo F16 (MIMO)
A_str = mat2str(sys_long.A);
B_str = mat2str(sys_long.B);
C_str = mat2str(eye(n_stati));
D_str = mat2str(zeros(n_stati, n_ingressi));

add_block('simulink/Continuous/State-Space', [modelName '/Dinamica F16 (4 Stati)'], 'Position', [150, 130, 250, 170]);
set_param([modelName '/Dinamica F16 (4 Stati)'], 'A', A_str, 'B', B_str, 'C', C_str, 'D', D_str);
add_line(modelName, 'Mux_Ingressi/1', 'Dinamica F16 (4 Stati)/1', 'autorouting', 'on');

% Sommatore Rumore
add_block('simulink/Math Operations/Sum', [modelName '/Somma Rumore'], 'Position', [300, 140, 320, 160]);
add_line(modelName, 'Dinamica F16 (4 Stati)/1', 'Somma Rumore/1', 'autorouting', 'on');
add_line(modelName, 'Rumore (22 Hz)/1', 'Somma Rumore/2', 'autorouting', 'on');

%% 4. Architettura di Filtri Anti-Aliasing (MIMO)
fs_camp = 10; f_nyquist = fs_camp / 2;

% Generazione state-space per filtro di Ordine 2 applicato a 4 canali
[b2, a2] = besself(2, 2*pi*f_nyquist);
sys_b2 = tf(b2, a2); sys_b2_mimo = append(sys_b2, sys_b2, sys_b2, sys_b2);
[Ab2, Bb2, Cb2, Db2] = ssdata(sys_b2_mimo);

add_block('simulink/Continuous/State-Space', [modelName '/Bessel Ordine 2'], 'Position', [400, 190, 500, 230]);
set_param([modelName '/Bessel Ordine 2'], 'A', mat2str(Ab2), 'B', mat2str(Bb2), 'C', mat2str(Cb2), 'D', mat2str(Db2));

% Generazione state-space per filtro di Ordine 4 applicato a 4 canali
[b4, a4] = besself(4, 2*pi*f_nyquist);
sys_b4 = tf(b4, a4); sys_b4_mimo = append(sys_b4, sys_b4, sys_b4, sys_b4);
[Ab4, Bb4, Cb4, Db4] = ssdata(sys_b4_mimo);

add_block('simulink/Continuous/State-Space', [modelName '/Bessel Ordine 4'], 'Position', [400, 280, 500, 320]);
set_param([modelName '/Bessel Ordine 4'], 'A', mat2str(Ab4), 'B', mat2str(Bb4), 'C', mat2str(Cb4), 'D', mat2str(Db4));

% Cablaggio ingressi dei filtri
add_line(modelName, 'Somma Rumore/1', 'Bessel Ordine 2/1', 'autorouting', 'on');
add_line(modelName, 'Somma Rumore/1', 'Bessel Ordine 4/1', 'autorouting', 'on');

%% 5. Campionamento A/D (Zero-Order Hold)
% Ramo 1: ADC Diretto (Senza Filtro -> Aliasing)
add_block('simulink/Discrete/Zero-Order Hold', [modelName '/ADC Senza Filtro'], 'Position', [550, 135, 580, 165]);
set_param([modelName '/ADC Senza Filtro'], 'SampleTime', num2str(1/fs_camp));
add_line(modelName, 'Somma Rumore/1', 'ADC Senza Filtro/1', 'autorouting', 'on');

% Ramo 2: ADC Dopo Bessel Ordine 2
add_block('simulink/Discrete/Zero-Order Hold', [modelName '/ADC Bessel 2'], 'Position', [550, 195, 580, 225]);
set_param([modelName '/ADC Bessel 2'], 'SampleTime', num2str(1/fs_camp));
add_line(modelName, 'Bessel Ordine 2/1', 'ADC Bessel 2/1', 'autorouting', 'on');

% Ramo 3: ADC Dopo Bessel Ordine 4
add_block('simulink/Discrete/Zero-Order Hold', [modelName '/ADC Bessel 4'], 'Position', [550, 285, 580, 315]);
set_param([modelName '/ADC Bessel 4'], 'SampleTime', num2str(1/fs_camp));
add_line(modelName, 'Bessel Ordine 4/1', 'ADC Bessel 4/1', 'autorouting', 'on');

%% 6. Routing Segnali nello Scope (Mux Matrix)
% Dobbiamo separare i vettori a 4 canali in canali singoli, per poi ri-unirli
% per stato fisico in modo da avere 4 finestre pulite nello Scope.

add_block('simulink/Signal Routing/Demux', [modelName '/Demux_Real'], 'Position', [350, 10, 355, 70]);
add_block('simulink/Signal Routing/Demux', [modelName '/Demux_Senza'], 'Position', [650, 120, 655, 180]);
add_block('simulink/Signal Routing/Demux', [modelName '/Demux_B2'], 'Position', [650, 180, 655, 240]);
add_block('simulink/Signal Routing/Demux', [modelName '/Demux_B4'], 'Position', [650, 270, 655, 330]);

set_param([modelName '/Demux_Real'], 'Outputs', '4');
set_param([modelName '/Demux_Senza'], 'Outputs', '4');
set_param([modelName '/Demux_B2'], 'Outputs', '4');
set_param([modelName '/Demux_B4'], 'Outputs', '4');

add_line(modelName, 'Dinamica F16 (4 Stati)/1', 'Demux_Real/1', 'autorouting', 'on');
add_line(modelName, 'ADC Senza Filtro/1', 'Demux_Senza/1', 'autorouting', 'on');
add_line(modelName, 'ADC Bessel 2/1', 'Demux_B2/1', 'autorouting', 'on');
add_line(modelName, 'ADC Bessel 4/1', 'Demux_B4/1', 'autorouting', 'on');

% Scope configurato con 4 finestre
add_block('simulink/Sinks/Scope', [modelName '/Confronto F16 Aliasing e Ritardo Filtri'], 'Position', [900, 150, 950, 250]);
set_param([modelName '/Confronto F16 Aliasing e Ritardo Filtri'], 'NumInputPorts', '4');

% Mux per riunire i dati per Stato e collegarli allo Scope
nomi_stati = sys_long.StateName;
for i = 1:4
    muxName = ['Mux_Stato_' num2str(i)];
    add_block('simulink/Signal Routing/Mux', [modelName '/' muxName], 'Position', [800, -20+100*i, 805, 40+100*i]);
    set_param([modelName '/' muxName], 'Inputs', '4', 'DisplayOption', 'bar');
    
    add_line(modelName, ['Demux_Real/' num2str(i)], [muxName '/1'], 'autorouting', 'on');
    add_line(modelName, ['Demux_Senza/' num2str(i)], [muxName '/2'], 'autorouting', 'on');
    add_line(modelName, ['Demux_B2/' num2str(i)], [muxName '/3'], 'autorouting', 'on');
    add_line(modelName, ['Demux_B4/' num2str(i)], [muxName '/4'], 'autorouting', 'on');
    
    % Connessione allo Scope
    add_line(modelName, [muxName '/1'], ['Confronto F16 Aliasing e Ritardo Filtri/' num2str(i)], 'autorouting', 'on');
    
    % Aggiunta blocco To Workspace per esportare i dati e plottarli da MATLAB
    toWsName = ['ToWorkspace_Stato_' num2str(i)];
    add_block('simulink/Sinks/To Workspace', [modelName '/' toWsName], 'Position', [900, -20+100*i+40, 950, 40+100*i+40]);
    set_param([modelName '/' toWsName], 'VariableName', ['sim_out_stato_' num2str(i)], 'SaveFormat', 'Timeseries');
    add_line(modelName, [muxName '/1'], [toWsName '/1'], 'autorouting', 'on');
end

save_system(modelName);
fprintf('\nModello Simulink "%s.slx" generato con successo.\n', modelName);

%% 7. Auto-Simulazione e Plottaggio dei Risultati in MATLAB
fprintf('Avvio simulazione automatica del modello Simulink...\n');
simOut = sim(modelName);

fprintf('Generazione dei plot direttamente in MATLAB...\n');
figure('Name', 'Risultati Simulink (Bessel Multiplo)', 'NumberTitle', 'off', 'Position', [50, 50, 1400, 800]);
titoli_grafici = {
    'Simulink: Posizione di Beccheggio (\theta)', 
    'Simulink: Rateo di Beccheggio (q)', 
    'Simulink: Velocità Longitudinale (U)', 
    'Simulink: Velocità Verticale (W)'
};

for i = 1:4
    subplot(2, 2, i);
    
    % Estraiamo la timeseries dal risultato di simulazione
    varName = ['sim_out_stato_' num2str(i)];
    ts = simOut.get(varName);
    
    tempo = ts.Time;
    dati = ts.Data; % Matrice con 4 colonne (Reale, Senza Filtro, Bessel 2, Bessel 4)
    
    % Reale F16
    plot(tempo, dati(:, 1), 'k--', 'LineWidth', 1.5); hold on;
    % ADC Senza Filtro
    plot(tempo, dati(:, 2), 'r', 'LineWidth', 1.5);
    % ADC Bessel Ordine 2
    plot(tempo, dati(:, 3), 'Color', [1 0.5 0], 'LineWidth', 2); % Arancione
    % ADC Bessel Ordine 4
    plot(tempo, dati(:, 4), 'b', 'LineWidth', 2); % Blu
    
    title(titoli_grafici{i}, 'FontSize', 12);
    xlabel('Tempo (s)');
    ylabel(nomi_stati{i});
    xlim([0 2.5]);
    grid on;
    
    if i == 1
        legend('Reale F16 (Senza rumore)', 'Aliasing grave (ADC diretto)', ...
               'Campionamento Bessel (Ordine 2)', 'Campionamento Bessel (Ordine 4)', ...
               'Location', 'best');
    end
end

fprintf('I grafici sono pronti! Puoi visualizzarli senza dover aprire lo Scope di Simulink.\n\n');
