function plot_analisi_bessel_dashboard(fs_camp, f_disturbo, A_min_target, ordini_da_testare)
% PLOT_ANALISI_BESSEL_DASHBOARD Genera la dashboard visuale per la scelta
% dell'ordine del filtro di Bessel, basata sulle specifiche fornite.
%
% Parametri in ingresso:
%   fs_camp           : Frequenza di campionamento ADC (Hz)
%   f_disturbo        : Frequenza del disturbo da abbattere (Stopband) (Hz)
%   A_min_target      : Attenuazione minima desiderata sul disturbo (dB)
%   ordini_da_testare : Vettore con gli ordini del filtro da simulare (es. 1:5)

    % 1. Calcoli Iniziali
    f_nyquist = fs_camp / 2;
    f_c = f_nyquist; % Taglio a Nyquist
    omega_c = 2 * pi * f_c;
    
    colori = lines(length(ordini_da_testare));
    
    % Preparazione figura principale
    figure('Name', 'Dashboard Progettazione Filtro di Bessel', 'NumberTitle', 'off', 'Position', [50, 50, 1400, 800]);

    % --- GRAFICO 1: Attenuazione (Bode Magnitudo) ---
    subplot(2, 2, 1);
    w = logspace(-1, 2.5, 1000); % Frequenze angolari (rad/s)
    f_asse = w / (2*pi); % Frequenze in Hz

    for i = 1:length(ordini_da_testare)
        n = ordini_da_testare(i);
        [b, a] = besself(n, omega_c);
        sys = tf(b, a);
        [mag, ~, ~] = bode(sys, w);
        mag_db = 20*log10(squeeze(mag));
        plot(f_asse, mag_db, 'Color', colori(i,:), 'LineWidth', 2); hold on;
    end

    xline(f_disturbo, 'r--', sprintf('Disturbo (fs = %d Hz)', f_disturbo), 'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.5);
    yline(-A_min_target, 'k--', sprintf('Target Amin (-%d dB)', A_min_target), 'LabelHorizontalAlignment', 'left', 'LineWidth', 1.5);
    plot(f_disturbo, -A_min_target, 'gO', 'MarkerSize', 10, 'LineWidth', 2, 'MarkerFaceColor', 'g');

    title('Attenuazione: Scelta Ordine n', 'FontSize', 12);
    xlabel('Frequenza (Hz)'); ylabel('Attenuazione (dB)');
    grid on; xlim([0 max(50, f_disturbo*1.5)]); ylim([-(A_min_target*2.5) 5]);
    
    leg_strs = arrayfun(@(n) sprintf('N=%d', n), ordini_da_testare, 'UniformOutput', false);
    legend(leg_strs, 'Location', 'SouthWest');

    % --- GRAFICO 2: Fase ---
    subplot(2, 2, 2);
    for i = 1:length(ordini_da_testare)
        n = ordini_da_testare(i);
        [b, a] = besself(n, omega_c);
        sys = tf(b, a);
        [~, phase, ~] = bode(sys, w);
        plot(f_asse, squeeze(phase), 'Color', colori(i,:), 'LineWidth', 1.5); hold on;
    end
    xline(f_c, 'k--', 'Taglio (fc)', 'LabelVerticalAlignment', 'bottom');
    title('Fase: Linear Phase Shift in Passabanda', 'FontSize', 12);
    xlabel('Frequenza (Hz)'); ylabel('Fase (Gradi)');
    grid on; xlim([0 f_c*2]);

    % --- GRAFICO 3: Ritardo di Gruppo ---
    subplot(2, 2, 3);
    w_col = w(:); % Assicuriamoci che w sia un vettore colonna
    for i = 1:length(ordini_da_testare)
        n = ordini_da_testare(i);
        [b, a] = besself(n, omega_c);
        sys = tf(b, a);
        [~, phase, ~] = bode(sys, w_col);
        % Squeeze produce sempre un vettore colonna (Nx1)
        ph_rad = unwrap(squeeze(phase) * pi / 180);
        
        % Derivata discreta: diff() restituisce (N-1)x1. 
        gd = -diff(ph_rad) ./ diff(w_col); 
        
        % Plottiamo rispetto alla frequenza (tagliando l'ultimo elemento)
        plot(f_asse(1:end-1), gd * 1000, 'Color', colori(i,:), 'LineWidth', 2); hold on;
    end
    xline(f_c, 'k--', 'Taglio (fc)');
    title('Ritardo di Gruppo: Costanza = No distorsione', 'FontSize', 12);
    xlabel('Frequenza (Hz)'); ylabel('Ritardo (ms)');
    grid on; xlim([0 f_c*2]); 
    % L'asse Y viene autocalato da MATLAB per evitare errori con ylim

    % --- GRAFICO 4: Ritardo Temporale Inevitabile ---
    subplot(2, 2, 4);
    f_seg = 2; % Segnale utile in banda
    fs_sim = 1000;
    t = 0:1/fs_sim:(2/f_seg); 
    y_in = sin(2*pi*f_seg*t);

    plot(t, y_in, 'k--', 'LineWidth', 2); hold on;
    for i = 1:length(ordini_da_testare)
        n = ordini_da_testare(i);
        [b, a] = besself(n, omega_c);
        sys = tf(b, a);
        y_out = lsim(sys, y_in, t);
        plot(t, y_out, 'Color', colori(i,:), 'LineWidth', 1.5); hold on;
    end
    title(sprintf('Ritardo Visivo sul Segnale Reale (%.1f Hz)', f_seg), 'FontSize', 12);
    xlabel('Tempo (s)'); ylabel('Ampiezza Segnale');
    grid on; 
    legend([{'Input'}, leg_strs], 'Location', 'SouthWest');

end
