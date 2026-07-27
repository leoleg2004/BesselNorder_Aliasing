function plot_confronto_aliasing(t_sim, Ts, x_nominale, u_nominale, x_aliasing, u_aliasing, x_bessel, u_bessel)
    % PLOT_CONFRONTO_ALIASING Genera i grafici per confrontare la simulazione
    % nominale, con aliasing e con il filtro di Bessel salvatore.
    
    t_plot_x = (0:t_sim) * Ts;
    t_plot_u = (0:t_sim-1) * Ts;
    
    % --- FIGURA 1: Gli Stati F16 ---
    figure('Name', 'La REALE Traiettoria dell''Aereo (Non le letture dei sensori!)', 'NumberTitle', 'off', 'Position', [50, 100, 1200, 800]);
    nomi_stati = {'\theta [rad]', 'q [rad/s]', 'U [ft/s]', 'W [ft/s]'};
    for i=1:4
        subplot(2,2,i);
        % Ideale Nominale
        stairs(t_plot_x, x_nominale(i,:), '--k', 'LineWidth', 1); hold on;
        % Senza Filtro
        stairs(t_plot_x, x_aliasing(i,:), 'r', 'LineWidth', 1.5); hold on;
        % Con Filtro
        stairs(t_plot_x, x_bessel(i,:), 'b', 'LineWidth', 1.5);
        
        title(['Stato: ' nomi_stati{i}], 'FontSize', 12);
        xlabel('Tempo [s]');
        grid on;
        if i==1
            legend('Ideale (Senza rumore)', 'Aliasing Grave (Senza Filtro)', 'Salvato dal Bessel', 'Location', 'best');
        end
    end
    
    % --- FIGURA 2: Gli Attuatori ---
    figure('Name', 'Azione di Controllo MPC (Gli Sforzi del Pilota Automatico)', 'NumberTitle', 'off', 'Position', [600, 100, 800, 800]);
    nomi_ingressi = {'Motore (T) [lbf]', 'Elevatore (\delta_e) [deg]', 'Flaperon (\delta_f) [deg]'};
    
    % Converti in gradi
    u_aliasing(2:3,:) = u_aliasing(2:3,:) * (180/pi);
    u_bessel(2:3,:)   = u_bessel(2:3,:) * (180/pi);
    u_nom = u_nominale;
    u_nom(2:3,:) = u_nom(2:3,:) * (180/pi);
    
    for i=1:3
        subplot(3,1,i);
        stairs(t_plot_u, u_nom(i,:), '--k', 'LineWidth', 1); hold on;
        stairs(t_plot_u, u_aliasing(i,:), 'r', 'LineWidth', 1.5); hold on;
        stairs(t_plot_u, u_bessel(i,:), 'b', 'LineWidth', 1.5);
        
        title(['Attuatore: ' nomi_ingressi{i}], 'FontSize', 12);
        xlabel('Tempo [s]');
        grid on;
        if i==1
            legend('Comando Ideale', 'MPC Impazzito (Aliasing)', 'MPC Stabile (Bessel)', 'Location', 'best');
        end
    end
    
    fprintf('\n==== FINE DIMOSTRAZIONE ====\n');
    fprintf('Guarda il grafico degli Attuatori: l''Aliasing fa vibrare il controllo disperatamente!\n');
end
