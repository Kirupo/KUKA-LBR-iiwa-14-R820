% run_trajectory.m -- Trajectory section (A: joint-space quintic, B: Cartesian line)
mdl = 'AssemMain'; load_system(mdl); init_params; nJ = 7;
qu = @(u) 10*u.^3 - 15*u.^4 + 6*u.^5;            % quintic blend, u in [0,1]: zero vel/acc at ends

robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
ee = robot.BodyNames{end}; fprintf('End-effector body: %s\n', ee);

% ---- A: joint space, all joints move together in 2 s, hold until 4 s ----
tA = (0:0.001:4)';
QA = q0 + qu(min(tA/2,1)).*deg2rad([20 -15 20 -20 25 -20 30]);

% ---- B: Cartesian line, 10 cm along base x, orientation held ----
% Phase 1 (0-2 s): joint-space move from q0 to a pose away from singularities
% Hold (2-2.5 s). Phase 2 (2.5-4.5 s): straight line. Hold until 5 s.
qS = q0; qS([2 4 6]) = [-0.5 -0.9 0.6];          % A2, A4, A6 bent away from zero
tB = (0:0.001:5)';
tw = (0:0.02:5)'; sw = qu(min(max((tw-2.5)/2,0),1));
T0 = getTransform(robot,qS,ee);
Qw = zeros(numel(tw),nJ); Qw(1,:) = qS; qk = qS; smin = inf;
for k = 2:numel(tw)
    Td = T0; Td(1:3,4) = T0(1:3,4) + sw(k)*[0.10;0;0];
    for it = 1:30
        Tc = getTransform(robot,qk,ee);
        ep = Td(1:3,4) - Tc(1:3,4);
        Re = Td(1:3,1:3)*Tc(1:3,1:3)';
        eo = 0.5*[Re(3,2)-Re(2,3); Re(1,3)-Re(3,1); Re(2,1)-Re(1,2)];
        e  = [eo; ep];
        if norm(e) < 1e-8, break; end
        Jg  = geometricJacobian(robot,qk,ee);               % 6x7, [angular; linear]
        dqk = (Jg'/(Jg*Jg' + 1e-4*eye(6)))*e;
        qk  = qk + dqk';
    end
    Qw(k,:) = qk;
    smin = min(smin, min(svd(geometricJacobian(robot,qk,ee))));
end
QB = zeros(numel(tB),nJ); i1 = tB < 2;
QB(i1,:)  = q0 + qu(tB(i1)/2).*(qS - q0);
QB(~i1,:) = interp1(tw,Qw,tB(~i1),'pchip');
Tf = getTransform(robot,Qw(end,:),ee);
jump = max(max(abs(diff(Qw))));
fprintf('Reference B: largest joint step %.4f rad per 0.02 s (must be small)\n', jump);
fprintf('Reference B: smallest singular value along the line %.4f (far from 0 is good)\n', smin);
fprintf('Reference B: planned path end error %.4f mm\n', 1e3*norm(Tf(1:3,4) - (T0(1:3,4)+[0.10;0;0])));
assert(jump < 0.1, 'Reference B still has a jump');

names = {'A_joint_space','B_cartesian_line'}; Qs = {QA,QB}; ts = {tA,tB}; res = struct();
for c = 1:2
    t = ts{c}; Q = Qs{c};
    use_traj = true; traj = struct('t',t,'q',Q);
    out = sim(mdl,'StopTime',num2str(t(end)));
    use_traj = false;
    E = zeros(numel(t),nJ); TAU = E; Qm = E; Qr = E;
    for i = 1:nJ
        Qr(:,i) = getq(out,sprintf('ref%d',i),t); Qm(:,i) = getq(out,sprintf('q%d',i),t);
        E(:,i) = Qr(:,i) - Qm(:,i); TAU(:,i) = getq(out,sprintf('tau%d',i),t);
    end
    rms_e = sqrt(mean(E.^2))'; max_e = max(abs(E))'; fin_e = E(end,:)'; ptau = max(abs(TAU))';
    M = table((1:nJ)',rms_e,max_e,fin_e,ptau,tau_max','VariableNames', ...
        {'J','rms_err_rad','max_err_rad','final_err_rad','peak_tau_Nm','tau_max'});
    fprintf('\nTrajectory %s\n',names{c}); disp(M); writetable(M,['results_traj_' names{c} '.csv']);

    idx = 1:20:numel(t); pd = zeros(numel(idx),3); pm = pd;
    for k = 1:numel(idx)
        Td = getTransform(robot,Q(idx(k),:),ee); Tm_ = getTransform(robot,Qm(idx(k),:),ee);
        pd(k,:) = Td(1:3,4)'; pm(k,:) = Tm_(1:3,4)';
    end
    ee_err = vecnorm(pd-pm,2,2);
    fprintf('End-effector error: max %.2f mm, final %.2f mm\n',1e3*max(ee_err),1e3*ee_err(end));
    res.(names{c}) = struct('M',M,'ee_err',ee_err,'pd',pd,'pm',pm);

    figure; for i = 1:nJ
        subplot(3,3,i); plot(t,Qr(:,i),'k--',t,Qm(:,i)); grid on;
        title(sprintf('A%d',i)); xlabel('t (s)'); ylabel('rad'); if i==1, legend('ref','measured'); end
    end; exportgraphics(gcf,['fig_traj_' names{c} '_joints.png'],'Resolution',300);
    figure; plot(t,E); grid on; xlabel('t (s)'); ylabel('error (rad)');
    legend(arrayfun(@(i)sprintf('A%d',i),1:nJ,'UniformOutput',false));
    title(['Tracking error: ' names{c}],'Interpreter','none');
    exportgraphics(gcf,['fig_traj_' names{c} '_error.png'],'Resolution',300);
    figure; plot3(pd(:,1),pd(:,2),pd(:,3),'k--',pm(:,1),pm(:,2),pm(:,3),'LineWidth',1.5); grid on; axis equal;
    legend('desired','measured'); title(['End-effector path: ' names{c}],'Interpreter','none');
    xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
    exportgraphics(gcf,['fig_traj_' names{c} '_ee.png'],'Resolution',300);
end
save('results_trajectory.mat','res','QA','QB','tA','tB');

function y = getq(o, name, tu)
    q = o.(name); [t, ia] = unique(q.Time);
    d = squeeze(q.Data); y = interp1(t, d(ia), tu);
end