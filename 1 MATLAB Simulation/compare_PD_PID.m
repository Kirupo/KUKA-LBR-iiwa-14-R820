% compare_PD_PID.m -- table and figures for the report
A = readtable('results_PD/results_metrics.csv'); B = readtable('results_PID/results_metrics.csv');
C = table(A.J, A.ess_rad, B.ess_rad, A.Ts_s, B.Ts_s, A.OS_dyn_pct, B.OS_dyn_pct, ...
    A.hold_sag_deg, B.hold_sag_deg, 'VariableNames', ...
    {'J','ess_PD_rad','ess_PID_rad','Ts_PD_s','Ts_PID_s','OS_PD_pct','OS_PID_pct','sag_PD_deg','sag_PID_deg'});
disp(C); writetable(C,'results_compare_PD_PID.csv');

figure; bar([abs(A.ess_rad) abs(B.ess_rad)]); set(gca,'YScale','log'); grid on;
legend('PD','PID'); xlabel('Joint'); ylabel('|final error| (rad)'); title('Steady-state error after a 0.1 rad step');
exportgraphics(gcf,'fig_compare_ess.png','Resolution',300);

P = load('results_PD/results_decentralized.mat'); Q = load('results_PID/results_decentralized.mat');
figure; k = 0;
for i = [2 4 6]
    k = k+1; subplot(1,3,k); hold on;
    r = P.single{i}.(sprintf('ref%d',i)); plot(r.Time,squeeze(r.Data),'k--');
    y = P.single{i}.(sprintf('q%d',i));   plot(y.Time,squeeze(y.Data));
    y = Q.single{i}.(sprintf('q%d',i));   plot(y.Time,squeeze(y.Data));
    grid on; title(sprintf('A%d',i)); xlabel('t (s)'); ylabel('rad'); if k==1, legend('ref','PD','PID'); end
end
exportgraphics(gcf,'fig_compare_steps.png','Resolution',300);