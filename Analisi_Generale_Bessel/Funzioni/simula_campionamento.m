function [y_camp, y_camp_filt, y_filtrato] = simula_campionamento(t_continuo, y_continuo, t_camp, sys_bessel)
% SIMULA_CAMPIONAMENTO Esegue il campionamento diretto e filtrato di un segnale
%
%   Sintassi:
%       [y_camp, y_camp_filt, y_filtrato] = simula_campionamento(t_continuo, y_continuo, t_camp, sys_bessel)
%
%   Input:
%       - t_continuo: vettore dei tempi ad alta risoluzione (quasi-continuo)
%       - y_continuo: segnale "analogico" ad alta risoluzione (segnale + rumore)
%       - t_camp: vettore dei tempi di campionamento (A/D)
%       - sys_bessel: filtro passa-basso analogico (oggetto tf)
%
%   Output:
%       - y_camp: Segnale campionato direttamente (possibile aliasing)
%       - y_camp_filt: Segnale campionato dopo il passaggio nel filtro
%       - y_filtrato: Segnale analogico pulito in uscita dal filtro

    % 1. Campionamento SENZA filtro (Sample & Hold diretto)
    y_camp = interp1(t_continuo, y_continuo, t_camp, 'nearest');
    
    % 2. Filtraggio analogico del segnale continuo
    % Usiamo lsim per simulare il passaggio del segnale nel circuito filtro
    % Applichiamo il filtro colonna per colonna nel caso di segnali multipli
    num_segnali = size(y_continuo, 2);
    y_filtrato = zeros(size(y_continuo));
    for i = 1:num_segnali
        y_filtrato(:, i) = lsim(sys_bessel, y_continuo(:, i), t_continuo);
    end
    
    % 3. Campionamento CON filtro anti-aliasing
    y_camp_filt = interp1(t_continuo, y_filtrato, t_camp, 'nearest');
end
