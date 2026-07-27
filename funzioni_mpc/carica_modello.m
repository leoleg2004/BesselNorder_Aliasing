function [A_long, B_ctrl] = carica_modello(filepath)
    % CARICA_MODELLO Carica le matrici di stato e di controllo dal file .mat
    %   Input:
    %       filepath - Percorso del file .mat (es. 'Dati_Mat/Dati_da_usare.mat')
    %   Output:
    %       A_long - Matrice di stato del sistema continuo (4x4)
    %       B_ctrl - Matrice di controllo del sistema continuo (4x3)
    
    data = load(filepath, 'sys_long');
    A_long = data.sys_long.A;
    B_long = data.sys_long.B;
    
    % Selezioniamo solo i primi 3 ingressi (Thrust, Elevator, Flaperon)
    % Ignoriamo eventuali altri ingressi presenti nel modello originale completo
    B_ctrl = B_long(:, 1:3); 
end
