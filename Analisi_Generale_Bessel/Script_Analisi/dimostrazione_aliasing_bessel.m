%% Dimostrazione: Filtro Anti-Aliasing sugli Stati Longitudinali (F16)
% Questo script carica il modello dinamico longitudinale completo dell'F16,
% ne estrae direttamente le variabili di stato e simula l'acquisizione digitale.
% L'esecuzione è modularizzata in step chiari e sequenziali tramite funzioni.

clc; clear; close all;

% Aggiunta percorsi relativi alle dipendenze spostate
addpath(fullfile(pwd, '../../funzioni_mpc'));
addpath(fullfile(pwd, '../Funzioni'));

fprintf('Avvio analisi Aliasing e Filtri di Bessel sull''F16...\n\n');

%% =================== MAIN EXECUTION ===================

% Step 1: Caricamento e configurazione del Modello Dinamico
[sys_stati, n_stati, n_ingressi] = step1_carica_modello();

% Step 2: Simulazione della vera traiettoria fisica continua
[t_continuo, y_continuo_pulito] = step2_simula_volo(sys_stati, n_ingressi);

% Step 3: Iniezione del disturbo sensoriale (Rumore)
[y_continuo, f_disturbo] = step3_inietta_rumore(t_continuo, y_continuo_pulito, n_stati);

% Step 4: Filtraggio hardware (Bessel) e Conversione A/D (Sampling)
[t_camp, y_camp, y_camp_filt, y_bessel_continuo] = step4_adc_e_filtri(t_continuo, y_continuo);

% Step 5: Rendering Grafico dei risultati (Vista Macro)
step5_plot_risultati(t_continuo, y_continuo, y_continuo_pulito, t_camp, y_camp, y_camp_filt, sys_stati, f_disturbo);

% Step 6: Lente d'ingrandimento sul campionamento e ritardo (Vista Micro)
step6_zoom_campionamento(t_continuo, y_continuo, y_bessel_continuo, t_camp, y_camp, y_camp_filt);


%% =================== LOCAL FUNCTIONS ===================

function [sys_stati, n_stati, n_ingressi] = step1_carica_modello()
    % Carica il modello MIMO sys_long e imposta C=I per esportare gli stati
    dataFile = '/Users/leonardoleggeri/Desktop/PROGETTI/Automazione/AutomationF16/Code/Studio_MIMO/F16MIMO/Dati_Mat/Dati_da_usare.mat';
    fprintf('[STEP 1] Caricamento modello sys_long da: %s\n', dataFile);
    
    data = load(dataFile, 'sys_long');
    sys_long = data.sys_long;
    
    n_stati = size(sys_long.A, 1);
    n_ingressi = size(sys_long.B, 2);
    
    % Trasformiamo le uscite in modo che corrispondano perfettamente agli stati fisici
    sys_stati = ss(sys_long.A, sys_long.B, eye(n_stati), zeros(n_stati, n_ingressi));
    sys_stati.StateName = sys_long.StateName;
    sys_stati.OutputName = sys_long.StateName;
end

function [t_continuo, y_continuo_pulito] = step2_simula_volo(sys_stati, n_ingressi)
    % Simula la manovra dell'aereo a tempo continuo (mondo reale)
    fprintf('[STEP 2] Simulazione dinamica ideale in volo continuo (gradino su elevatore)...\n');
    fs_analog = 1000; % 1 kHz di simulazione fisica
    t_continuo = (0:1/fs_analog:3)'; % 3 secondi
    
    % Gradino unitario sul SECONDO ingresso (Elevatore)
    u_ingresso = zeros(length(t_continuo), n_ingressi);
    u_ingresso(:, 2) = 1; 
    
    y_continuo_pulito = lsim(sys_stati, u_ingresso, t_continuo);
end

function [y_continuo, f_disturbo] = step3_inietta_rumore(t_continuo, y_continuo_pulito, n_stati)
    % Inietta un disturbo ad alta frequenza che simula vibrazioni lette dai sensori
    f_disturbo = 22; % Hz
    fprintf('[STEP 3] Iniezione rumore sensoriale a %d Hz (genererà Aliasing)...\n', f_disturbo);
    
    y_continuo = zeros(size(y_continuo_pulito));
    for i = 1:n_stati
        ampiezza_disturbo = 0.20 * max(abs(y_continuo_pulito(:, i))); % 20% della dinamica
        if ampiezza_disturbo == 0, ampiezza_disturbo = 0.5; end 
        
        y_disturbo = ampiezza_disturbo * sin(2*pi*f_disturbo*t_continuo);
        y_continuo(:, i) = y_continuo_pulito(:, i) + y_disturbo;
    end
end

function [t_camp, y_camp, y_camp_filt, y_bessel_continuo] = step4_adc_e_filtri(t_continuo, y_continuo)
    % Discretizza i segnali simulando il convertitore A/D, con e senza filtro hardware
    fs_camp = 10; % ADC a 10 Hz
    f_nyquist = fs_camp / 2; % Nyquist a 5 Hz
    t_camp = (0:1/fs_camp:3)';
    fprintf('[STEP 4] Campionamento ADC a %d Hz e Filtraggio Bessel...\n', fs_camp);
    
    % Creazione Filtro Bessel e Conversione (tramite funzione esterna)
    ordine_filtro = 4;
    sys_bessel = crea_filtro_bessel(ordine_filtro, f_nyquist);
    [y_camp, y_camp_filt, y_bessel_continuo] = simula_campionamento(t_continuo, y_continuo, t_camp, sys_bessel);
end

function step5_plot_risultati(t_continuo, y_continuo, y_continuo_pulito, t_camp, y_camp, y_camp_filt, sys_stati, f_disturbo)
    % Renderizza il confronto finale su una finestra 2x2
    fprintf('[STEP 5] Creazione dei grafici di confronto...\n');
    
    figure('Name', 'Impatto Devastante dell''Aliasing vs Filtro Bessel', 'NumberTitle', 'off', 'Position', [50, 50, 1400, 800]);
    n_stati = length(sys_stati.StateName);
    nomi_stati = sys_stati.StateName;
    titoli_grafici = {
        'Posizione di Beccheggio (\theta)', 
        'Rateo di Beccheggio (q)', 
        'Velocità Longitudinale (U)', 
        'Velocità Verticale (W)'
    };

    for i = 1:n_stati
        subplot(2, 2, i);
        
        % Segnale fisico inquinato (grigio)
        plot(t_continuo, y_continuo(:, i), 'Color', [0.8 0.8 0.8], 'LineWidth', 0.5); hold on;
        
        % Dinamica Ideale di background (nera tratteggiata)
        plot(t_continuo, y_continuo_pulito(:, i), 'k--', 'LineWidth', 1.5);
        
        % Sottocampionamento Sporco (Aliasing rosso)
        plot(t_camp, y_camp(:, i), 'r-o', 'LineWidth', 1.5, 'MarkerSize', 6, 'MarkerFaceColor', 'r'); hold on;
        
        % Campionato CON filtro Bessel (blu)
        plot(t_camp, y_camp_filt(:, i), 'b-o', 'LineWidth', 2, 'MarkerSize', 5, 'MarkerFaceColor', 'b');
        
        title(titoli_grafici{i}, 'FontSize', 13);
        xlabel('Tempo (s)', 'FontSize', 11);
        ylabel(nomi_stati{i}, 'FontSize', 11);
        
        xlim([0 2.5]); 
        grid on;
        
        if i == 1
            legend(sprintf('Segnale Fisico (Con Rumore a %d Hz)', f_disturbo), ...
                   'Dinamica Ideale Aereo', 'Sottocampionamento (Aliasing grave)', ...
                   'Filtrato con Bessel', 'Location', 'best', 'FontSize', 10);
        end
    end
end

function step6_zoom_campionamento(t_continuo, y_continuo, y_bessel_continuo, t_camp, y_camp, y_camp_filt)
    % Mostra come funziona intimamente il campionamento A/D e il ritardo di fase.
    fprintf('[STEP 6] Creazione grafico microscopico del campionamento e ritardo...\n');
    
    figure('Name', 'Lente d''Ingrandimento: ADC e Ritardo Bessel', 'NumberTitle', 'off', 'Position', [100, 100, 1200, 600]);
    
    % Scegliamo di fare lo zoom sullo stato 2 (Rateo di Beccheggio q)
    idx_stato = 2; 
    
    % 1) Segnale analogico sporco in arrivo dal sensore
    plot(t_continuo, y_continuo(:, idx_stato), 'Color', [0.7 0.7 0.7], 'LineWidth', 1); hold on;
    
    % 2) Segnale analogico in uscita dal filtro Bessel (pulito ma in ritardo)
    plot(t_continuo, y_bessel_continuo(:, idx_stato), 'c-', 'LineWidth', 2);
    
    % 3) Istanti di campionamento ADC senza filtro (Aliasing - punti disconnessi dalla realtà)
    stem(t_camp, y_camp(:, idx_stato), 'r', 'LineWidth', 1.5, 'MarkerFaceColor', 'r', 'MarkerSize', 6);
    
    % 4) Istanti di campionamento ADC con filtro (Campionamento sicuro, ma sul segnale ritardato)
    stem(t_camp, y_camp_filt(:, idx_stato), 'b', 'LineWidth', 1.5, 'MarkerFaceColor', 'b', 'MarkerSize', 6);
    
    title('LENTE D''INGRANDIMENTO: Come l''ADC vede il segnale nel tempo', 'FontSize', 14);
    xlabel('Tempo (s)', 'FontSize', 12);
    ylabel('Rateo di Beccheggio q (rad/s)', 'FontSize', 12);
    
    % Zoom in una piccola porzione di tempo per vedere i singoli sample
    xlim([0.2 1.2]); 
    grid on;
    
    legend('Segnale Sensore (Analogico Noisy)', ...
           'Segnale post-Bessel (Analogico Pulito ma in RITARDO)', ...
           'Punti ADC Senza Filtro (Prende il rumore a caso -> ALIASING)', ...
           'Punti ADC Con Filtro (Prende il segnale pulito in ritardo)', ...
           'Location', 'best', 'FontSize', 11);
           
    fprintf('\n=== ESECUZIONE COMPLETATA ===\n');
end
