% retune_pid.m -- independent joint PID: smaller integral gain + set-point weighting (run once)
% Kp, Kd stay as designed in tune_gains.m (Kp = wn^2*J, Kd = 2*wn*J).
G  = load('gains.mat'); Kp = G.Kp; Kd = G.Kd; g0 = G.g0;
if isfield(G,'wn'), wn = G.wn; else, wn = 2*pi*[1.5 1.5 2 2 3 3 3]; end
Ki  = 0.20*wn.*Kp;      % integral gain ratio
bsp = 0.5;              % set-point weight on the proportional term
save('gains.mat','Kp','Kd','Ki','wn','g0','bsp');
fprintf('Kp = %s\nKd = %s\nKi = %s\nset-point weight b = %.2f\n',mat2str(Kp,4),mat2str(Kd,4),mat2str(Ki,4),bsp);
