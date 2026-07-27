% =========================================================================
% Copyright (c) 2026 Ing. Leggeri Leonardo
% =========================================================================

function u_applicata = mpc_wrapper_simulink(x)
    global mpc_prob_global dU_max_global u_previous_global A_long_ds_global options_global
    
    if isempty(u_previous_global)
        u_previous_global = [0;0;0];
    end
    
    % Safety check: se lo stato diverge (es. per colpa dell'aliasing) quadprog va in blocco (stalla)
    if any(isnan(x)) || any(isinf(x)) || max(abs(x)) > 1e6
        u_applicata = [0;0;0];
        return;
    end
    
    nx = mpc_prob_global.nx;
    nu = mpc_prob_global.nu;
    N = mpc_prob_global.N;
    
    % --- Precomputazione Matrici Invarianti ---
    A_rate = zeros(nu*2*N, mpc_prob_global.n_vars); 
    b_rate_base = zeros(nu*2*N, 1);
    for k = 1:N
        idx_u = (k-1)*nu+1:k*nu;
        A_rate((k-1)*2*nu+1:k*2*nu, idx_u) = [eye(nu); -eye(nu)];
        if k > 1
            idx_u_prev = (k-2)*nu+1:(k-1)*nu;
            A_rate((k-1)*2*nu+1:k*2*nu, idx_u_prev) = [-eye(nu); eye(nu)];
            b_rate_base((k-1)*2*nu+1:k*2*nu) = [dU_max_global; dU_max_global];
        end
    end
    A_ineq_tot = [mpc_prob_global.A_ineq_stat; A_rate];
    
    beq = zeros(N*nx, 1);
    beq(1:nx) = A_long_ds_global * x; 
    
    b_rate = b_rate_base;
    b_rate(1:2*nu) = [dU_max_global + u_previous_global; dU_max_global - u_previous_global];
    b_ineq_tot = [mpc_prob_global.b_ineq_stat; b_rate];
    
    if isempty(options_global)
        options_global = optimoptions('quadprog', 'Display', 'off');
    end
    
    [z_opt, ~, exitflag] = quadprog(mpc_prob_global.H, mpc_prob_global.f, A_ineq_tot, b_ineq_tot, mpc_prob_global.Aeq_base, beq, mpc_prob_global.lb, mpc_prob_global.ub, [], options_global);
    
    if exitflag <= 0
        u_applicata = u_previous_global;
    else
        u_applicata = z_opt(1:nu);
    end
    
    u_previous_global = u_applicata;
end
