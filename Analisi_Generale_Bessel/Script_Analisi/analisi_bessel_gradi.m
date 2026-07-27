%% Analisi Guidata: Scelta del Grado del Filtro di Bessel (Modulare Esterna)
% Questo script guida nella progettazione di un filtro di Bessel.
% L'esecuzione visiva è stata completamente delegata a una funzione esterna
% "plot_analisi_bessel_dashboard.m" in modo da poter essere portata in giro
% e riutilizzata in qualsiasi altro progetto.

clc; clear; close all;

% Aggiunta percorsi relativi alle dipendenze spostate
addpath(fullfile(pwd, '../../funzioni_mpc'));
addpath(fullfile(pwd, '../Funzioni'));

fprintf('========================================================\n');
fprintf('   SCELTA GUIDATA DELL''ORDINE DEL FILTRO DI BESSEL\n');
fprintf('========================================================\n\n');

%% =================== PARAMETRI UTENTE ===================
% Modifica liberamente questi valori per analizzare altri scenari o progetti!
fs_camp = 40;            % Frequenza di campionamento dell'ADC (Hz)
f_disturbo = 32;         % Frequenza del disturbo da eliminare (Stopband, fs) (Hz)
A_min_target = 10;       % Attenuazione minima desiderata sul disturbo (dB)
ordini_da_testare = 1:5; % Gradi del filtro da analizzare

%% =================== LOGICA DI CALCOLO ===================
f_nyquist = fs_camp / 2;
f_c = f_nyquist; % Taglio a Nyquist per evitare Aliasing
f_r = f_disturbo / f_c; % Transition Sharpness

fprintf('>> CALCOLI E SPECIFICHE\n');
fprintf(' - Freq. Taglio Passabanda (fc) : %.2f Hz\n', f_c);
fprintf(' - Freq. Disturbo Stopband (fs) : %.2f Hz\n', f_disturbo);
fprintf(' - Attenuazione Minima (Amin)   : %d dB\n', A_min_target);
fprintf(' - Transition Sharpness (fr)    : %.2f\n', f_r);
fprintf(' Cerchiamo l''ordine n che copra il target nel grafico di Bode.\n\n');

%% =================== PLOT MODULARE ===================
disp('>> Generazione Dashboard (Tramite Funzione Esterna e Portabile)...');
% Questa funzione è salvata in Analisi_Generale_Bessel/Funzioni/
% e contiene tutti i plot di Bode, Fase, Ritardo Gruppo e Dominio del Tempo.
plot_analisi_bessel_dashboard(fs_camp, f_disturbo, A_min_target, ordini_da_testare);

fprintf('\nCONCLUSIONE E TRADE-OFF:\n');
fprintf('Guardando il grafico in alto a sinistra, per superare il target (Cerchio Verde) servono ordini alti.\n');
fprintf('Tuttavia, il grafico in basso a destra mostra chiaramente che ordini alti introducono un forte ritardo temporale.\n');
fprintf('=== ESECUZIONE COMPLETATA ===\n');
