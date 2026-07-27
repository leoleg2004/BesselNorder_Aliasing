function [storia_x_vera, storia_u, storia_costo] = simula_mpc_bessel(mpc_prob, x_iniziale, t_sim, A_long, B_ctrl, A_long_ds, dU_max, Ts, usa_filtro, sys_bessel_mimo)
    % SIMULA_MPC_BESSEL Simula l'F16 in anello chiuso con l'MPC in modo IBRIDO.
    % Il controllore gira in discreto a Ts = 0.1s.
    % L'aereo vola in continuo con dt = 0.001s.
    % I sensori subiscono un forte disturbo a 22 Hz, che causa Aliasing se non filtrato.
    
    nx = mpc_prob.nx;
    nu = mpc_prob.nu;
    N = mpc_prob.N;
    n_vars = mpc_prob.n_vars;
    
    storia_x_vera = zeros(nx, t_sim+1); 
    storia_x_vera(:,1) = x_iniziale;
    storia_u = zeros(nu, t_sim);
    storia_costo = zeros(1, t_sim);
    
    x_vero = x_iniziale;
    u_previous = [0;0;0]; 
    options = optimoptions('quadprog', 'Display', 'off');
    
    % --- Precomputazione Matrici per Rate-Limit ---
    A_rate = zeros(nu*2*N, n_vars); 
    b_rate_base = zeros(nu*2*N, 1);
    for k = 1:N
        idx_u = (k-1)*nu+1:k*nu;
        A_rate((k-1)*2*nu+1:k*2*nu, idx_u) = [eye(nu); -eye(nu)];
        if k > 1
            idx_u_prev = (k-2)*nu+1:(k-1)*nu;
            A_rate((k-1)*2*nu+1:k*2*nu, idx_u_prev) = [-eye(nu); eye(nu)];
            b_rate_base((k-1)*2*nu+1:k*2*nu) = [dU_max; dU_max];
        end
    end
    A_ineq_tot = [mpc_prob.A_ineq_stat; A_rate];
    
    % --- Inizializzazione Filtro di Bessel (Spazio di Stato Continuo) ---
    if usa_filtro
        Af = sys_bessel_mimo.A;
        Bf = sys_bessel_mimo.B;
        Cf = sys_bessel_mimo.C;
        Df = sys_bessel_mimo.D;
        % Inizializza lo stato del filtro al suo valore di regime per l'input costante iniziale
        % altrimenti il filtro parte da zero causando un enorme errore transitorio letto dall'MPC!
        xf_bessel = -Af \ (Bf * x_iniziale); 
    end
    
    % --- Parametri Simulazione Continua ---
    dt = 0.001; 
    micro_steps = round(Ts / dt); 
    t_fisico = 0;
    
    % Carica i parametri del disturbo dalla configurazione centralizzata
    [freq_disturbo, noise_amp] = configura_disturbo_aliasing();

    for t = 1:t_sim
        % 1. L'MPC ACQUISISCE LA MISURA
        % Al primo step assume misura perfetta. Dallo step 2 usa la misura calcolata dal loop continuo precedente.
        if t == 1
            x_misurato = x_iniziale;
        else
            x_misurato = x_last_measured;
        end
        
        % 2. CALCOLO MPC (Lavora solo in discreto col suo modello A_long_ds)
        beq = zeros(N*nx, 1);
        beq(1:nx) = A_long_ds * x_misurato;
        
        b_rate = b_rate_base;
        b_rate(1:2*nu) = [dU_max + u_previous; dU_max - u_previous];
        b_ineq_tot = [mpc_prob.b_ineq_stat; b_rate];
        
        [z_opt, fval, exitflag] = quadprog(mpc_prob.H, mpc_prob.f, A_ineq_tot, b_ineq_tot, mpc_prob.Aeq_base, beq, mpc_prob.lb, mpc_prob.ub, [], options);
        if isempty(fval)
            storia_costo(t) = NaN;
        else
            storia_costo(t) = fval;
        end
        
        if exitflag < 0
            % Se l'aliasing fa impazzire lo stimatore, l'aereo esce dal CIS e va in infeasible
            u_applicata = u_previous;
        else
            u_applicata = z_opt(1:nu);
        end
        storia_u(:, t) = u_applicata;
        
        % 3. SIMULAZIONE FISICA CONTINUA (Il mondo reale si muove mentre il PC aspetta il prossimo Ts)
        for k = 1:micro_steps
            t_fisico = t_fisico + dt;
            
            % Evoluzione Aerodinamica Vera (Eulero)
            dx = A_long * x_vero + B_ctrl * u_applicata;
            x_vero = x_vero + dx * dt;
            
            % I Sensori vibrano! Generazione segnale analogico sporco
            y_sensor = x_vero + noise_amp .* sin(2*pi*freq_disturbo * t_fisico);
            
            % Il circuito elettronico di Bessel pulisce il segnale analogico
            if usa_filtro
                dxf = Af * xf_bessel + Bf * y_sensor;
                xf_bessel = xf_bessel + dxf * dt;
                y_filter_out = Cf * xf_bessel + Df * y_sensor;
            end
        end
        
        % 4. CAMPIONAMENTO E FINE STEP (L'ADC scatta la "foto" alla fine di Ts)
        if usa_filtro
            x_last_measured = y_filter_out;
        else
            x_last_measured = y_sensor; % Il PC campiona l'aliasing grave!
        end
        
        storia_x_vera(:, t+1) = x_vero;
        u_previous = u_applicata;
    end
end
