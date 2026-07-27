% =========================================================================
% Copyright (c) 2026 Ing. Leggeri Leonardo
% Tutti i diritti riservati.
% =========================================================================

function [freq_disturbo, noise_amp] = configura_disturbo_aliasing()
    % CONFIGURA_DISTURBO_ALIASING
    % Questa funzione centralizza la configurazione del disturbo che viene
    % iniettato sui sensori dell'aereo durante la simulazione.
    % Modificando i valori qui, cambierà l'entità dell'aliasing in tutti 
    % gli script (main_mpc_aliasing_bessel.m e run_simulink_demo.m).
    
    % Frequenza del disturbo (rumore continuo o vibrazione strutturale).
    % Esempio: 22 Hz. Essendo campionato a 10 Hz (Ts = 0.1), causerà 
    % un effetto di aliasing distruttivo apparente a bassa frequenza (2 Hz).
    freq_disturbo = 22; % Hz
    
    % Ampiezza del disturbo per ciascuno degli stati misurati:
    % [Pitch_theta (rad); Pitch_rate_q (rad/s); Vel_U (ft/s); Vel_W (ft/s)]
    % Note: Aumentare questi valori rende l'aliasing più visibile e distruttivo 
    % sulla reale traiettoria del velivolo.
    noise_amp = [0.5; 2.0; 50; 50]; 
end
