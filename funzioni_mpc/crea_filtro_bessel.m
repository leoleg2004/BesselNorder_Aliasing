function sys_bessel = crea_filtro_bessel(ordine, f_taglio)
% CREA_FILTRO_BESSEL Genera la funzione di trasferimento di un filtro di Bessel
%
%   Sintassi:
%       sys_bessel = crea_filtro_bessel(ordine, f_taglio)
%
%   Input:
%       - ordine: grado del filtro di Bessel (es. 1, 2, 3, 4)
%       - f_taglio: frequenza di taglio desiderata (in Hz)
%
%   Output:
%       - sys_bessel: oggetto 'tf' rappresentante il filtro passa-basso analogico

    % Conversione da Hertz a radianti al secondo
    omega_c = 2 * pi * f_taglio;
    
    % Calcolo dei coefficienti del filtro di Bessel normalizzato
    [b, a] = besself(ordine, omega_c);
    
    % Creazione del sistema a tempo continuo
    sys_bessel = tf(b, a);
end
