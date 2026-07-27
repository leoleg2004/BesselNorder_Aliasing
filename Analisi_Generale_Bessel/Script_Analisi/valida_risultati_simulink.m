%% Script per Simulare e Validare il modello Simulink dell'Aliasing
% Questo script carica i parametri necessari nel workspace ed esegue
% il modello Simulink "Demo_Aliasing_Bessel_MIMO.slx" già generato,
% estraendo i dati e plottando i risultati validati.

clc; clear; close all;

% 1. Configurazione Percorsi
addpath(fullfile(pwd, '../Funzioni'));
addpath(fullfile(pwd, '../../funzioni_mpc'));
modelName = 'Demo_Aliasing_Bessel_MIMO';

% 2. Caricamento Dati Aereo F-16
dataFile = fullfile(pwd, '../Dati_Mat/Dati_da_usare.mat');
load(dataFile, 'A_long', 'B_ctrl', 'sys_long');
n_stati = size(A_long, 1);
n_ingressi = size(B_ctrl, 2);

C_long = eye(n_stati);
D_long = zeros(n_stati, n_ingressi);
nomi_stati = sys_long.StateName;

% 3. Calcolo Filtri di Bessel (richiesti dalle variabili del modello Simulink)
fs_camp = 10; 
f_nyquist = fs_camp / 2;

% Bessel Ordine 2
sys_b2 = crea_filtro_bessel(2, f_nyquist);
sys_b2_mimo = append(sys_b2, sys_b2, sys_b2, sys_b2);
[Ab2, Bb2, Cb2, Db2] = ssdata(sys_b2_mimo);

% Bessel Ordine 4
sys_b4 = crea_filtro_bessel(4, f_nyquist);
sys_b4_mimo = append(sys_b4, sys_b4, sys_b4, sys_b4);
[Ab4, Bb4, Cb4, Db4] = ssdata(sys_b4_mimo);

% 4. Avvio Simulazione
if ~exist([modelName '.slx'], 'file')
    error('Modello Simulink non trovato. Esegui prima "crea_modello_simulink.m" per generarlo.');
end

fprintf('Avvio simulazione automatica del modello Simulink (%s)...\n', modelName);
simOut = sim(modelName);

% 5. Plottaggio Risultati
fprintf('Generazione dei plot di validazione in MATLAB...\n');
figure('Name', 'Validazione Simulink (Bessel Multiplo)', 'NumberTitle', 'off', 'Position', [50, 50, 1400, 800]);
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

fprintf('I grafici di validazione sono pronti!\n\n');
