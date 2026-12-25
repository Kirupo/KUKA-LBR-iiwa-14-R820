% lecture_trajectories.m -- the examples of the Trajectory Generation lecture, same numbers
diary off; if isfile('results_lecture_trajectories.txt'), delete('results_lecture_trajectories.txt'); end
diary('results_lecture_trajectories.txt');
t0 = 2; tf = 4; qa = 10; qb = 60; t = linspace(t0,tf,401);
Ac = [t0^3 t0^2 t0 1; tf^3 tf^2 tf 1; 3*t0^2 2*t0 1 0; 3*tf^2 2*tf 1 0]; cc = Ac\[qa;qb;0;0];
fprintf('Cubic    q(t) = %.4g t^3 + %.4g t^2 + %.4g t + %.4g\n',cc);
Aq = [t0.^(5:-1:0); tf.^(5:-1:0); 5*t0^4 4*t0^3 3*t0^2 2*t0 1 0; 5*tf^4 4*tf^3 3*tf^2 2*tf 1 0; ...
      20*t0^3 12*t0^2 6*t0 2 0 0; 20*tf^3 12*tf^2 6*tf 2 0 0]; cq = Aq\[qa;qb;0;0;0;0];
fprintf('Quintic  coefficients a5..a0 = %s\n',mat2str(cq.',5));
qc = polyval(cc,t); vc = polyval(polyder(cc),t); ac = polyval(polyder(polyder(cc)),t);
qq = polyval(cq,t); vq = polyval(polyder(cq),t); aq = polyval(polyder(polyder(cq)),t);
T = 4; vmax = 20; tb = (qa-qb+vmax*T)/vmax; am = vmax/tb; tau = linspace(0,T,401);
fprintf('Trapezoidal: blend time %.3f s, acceleration %.3f deg/s^2\n',tb,am);
qT = zeros(size(tau)); vT = qT; aT = qT;
for k = 1:numel(tau), x = tau(k);
    if x < tb, qT(k) = qa+0.5*am*x^2; vT(k) = am*x; aT(k) = am;
    elseif x < T-tb, qT(k) = qa+vmax*(x-tb/2); vT(k) = vmax;
    else, qT(k) = qb-0.5*am*(T-x)^2; vT(k) = am*(T-x); aT(k) = -am; end
end
amax = 13.33; tfm = 2*sqrt((qb-qa)/amax); ts = tfm/2; tm = linspace(0,tfm,401);
fprintf('Minimum time with a_max = %.2f deg/s^2: t_f = %.4f s\n',amax,tfm);
qM = zeros(size(tm)); vM = qM; aM = qM;
for k = 1:numel(tm), x = tm(k);
    if x < ts, qM(k) = qa+0.5*amax*x^2; vM(k) = amax*x; aM(k) = amax;
    else, qM(k) = qb-0.5*amax*(tfm-x)^2; vM(k) = amax*(tfm-x); aM(k) = -amax; end
end
S = {t,qc,vc,ac,'Cubic'; t,qq,vq,aq,'Quintic'; tau,qT,vT,aT,'Trapezoidal velocity'; tm,qM,vM,aM,'Minimum time'};
lab = {'position (deg)','velocity (deg/s)','acceleration (deg/s^2)'};
figure('Position',[100 100 1250 700]);
for c = 1:4, for r = 1:3
    subplot(3,4,(r-1)*4+c); plot(S{c,1},S{c,1+r},'LineWidth',1.3); grid on; ylabel(lab{r});
    if r == 1, title(S{c,5}); end, if r == 3, xlabel('t (s)'); end
end, end
exportgraphics(gcf,'fig_lecture_trajectories.png','Resolution',300);
diary off;