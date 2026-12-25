% analyze_results.m -- run right after run_tests (same workspace)
nJ = 7; tu = (tstep:0.001:3)';
exportgraphics(gcf,'fig_decentralized_steps.png','Resolution',300);
writetable(R,'results_decentralized.csv');
save('results_decentralized.mat','R','hold_out','single','all_out','Kp','Kd','tau_max');

OSd = zeros(nJ,1); Ts = OSd; ess = OSd; ptau = OSd; coup = OSd;
for i = 1:nJ
    y  = getq(single{i}, sprintf('q%d',i), tu);
    ya = getq(all_out,   sprintf('q%d',i), tu);
    yf = y(end); mv = yf - y(1); sg = sign(mv);
    OSd(i) = max(0, sg*(max(sg*y) - sg*yf)) / abs(mv) * 100;   % % of the move made
    k = find(abs(y - yf) > 0.02*abs(mv), 1, 'last');            % 2% band about final value
    if isempty(k), Ts(i) = 0; elseif k == numel(tu), Ts(i) = NaN; else, Ts(i) = tu(k+1) - tstep; end
    ess(i)  = q0(i) + 0.1 - yf;                                  % error vs reference (gravity)
    ptau(i) = max(abs(squeeze(single{i}.(sprintf('tau%d',i)).Data)));
    coup(i) = max(abs(y - ya));
end

% Gravity check: torque the controller needs to hold vs Robotics Toolbox model
robot = importrobot('AssemMain'); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
qe   = arrayfun(@(i) hold_out.(sprintf('q%d',i)).Data(end),   1:nJ);
tsim = arrayfun(@(i) hold_out.(sprintf('tau%d',i)).Data(end), 1:nJ);
trb  = gravityTorque(robot, qe);

T = table((1:nJ)', rad2deg(R.hold_sag_rad), OSd, Ts, ess, ptau, tau_max', coup, tsim', trb', ...
  'VariableNames',{'J','hold_sag_deg','OS_dyn_pct','Ts_s','ess_rad','peak_tau_Nm','tau_max','coupling_rad','tau_hold_sim','tau_hold_rbt'});
disp(T); writetable(T,'results_metrics.csv');

figure; bar(rad2deg(R.hold_sag_rad)); grid on;
xlabel('Joint'); ylabel('Hold sag (deg)'); title('Gravity sag, PD only');
exportgraphics(gcf,'fig_hold_sag.png','Resolution',300);

function y = getq(o, name, tu)
    q = o.(name); [t, ia] = unique(q.Time);
    d = squeeze(q.Data); y = interp1(t, d(ia), tu);
end