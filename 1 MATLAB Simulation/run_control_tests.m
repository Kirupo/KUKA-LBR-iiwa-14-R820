% run_control_tests.m -- step tests and trajectories A, B with three controllers
%   IJC : independent joint control (PID per joint + per-joint reference feedforward)
%   PDG : centralized, PD + gravity compensation
%   CTC : centralized, computed torque (inverse dynamics control)
% Results go to the folder results_final.
mdl = 'AssemMain'; load_system(mdl); nJ = 7;
RC_names = {'IJC','PDG','CTC'}; RC_modes = [0 1 2];
RC_dir = 'results_final'; if ~exist(RC_dir,'dir'), mkdir(RC_dir); end
use_traj = false; use_I = true; use_ff = true; ctrl_mode = 0; dq = zeros(1,nJ); init_params;
robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
ee = robot.BodyNames{end};
global CC; CC.robot = robot;                      % rigid-body model used by central_law.m
qu   = @(u) 10*u.^3 - 15*u.^4 + 6*u.^5;            % quintic blend and its derivatives
qu1  = @(u) 30*u.^2 - 60*u.^3 + 30*u.^4;
qu2  = @(u) 60*u - 180*u.^2 + 120*u.^3;

% =============== references ===============
% A: joint space, all joints together in 2 s, hold until 4 s
TA = 2; tA = (0:0.001:4)'; uA = min(tA/TA,1); dA = deg2rad([20 -15 20 -20 25 -20 30]);
trA.t = tA; trA.q = q0 + qu(uA).*dA; trA.qd = qu1(uA).*dA/TA; trA.qdd = qu2(uA).*dA/TA^2;

% B: approach in joint space (0-2 s), hold, straight line 10 cm along x (2.5-4.5 s), hold until 6 s
qS = q0; qS([2 4 6]) = [-0.5 -0.9 0.6];
tB = (0:0.001:6)'; tw = (0:0.02:6)'; sw = qu(min(max((tw-2.5)/2,0),1));
T0 = getTransform(robot,qS,ee); Qw = zeros(numel(tw),nJ); Qw(1,:) = qS; qk = qS;
for k = 2:numel(tw)
    Td = T0; Td(1:3,4) = T0(1:3,4) + sw(k)*[0.10;0;0];
    for it = 1:30
        Tc = getTransform(robot,qk,ee);
        ep = Td(1:3,4) - Tc(1:3,4); Re = Td(1:3,1:3)*Tc(1:3,1:3)';
        eo = 0.5*[Re(3,2)-Re(2,3); Re(1,3)-Re(3,1); Re(2,1)-Re(1,2)];
        e  = [eo; ep]; if norm(e) < 1e-9, break; end
        Jg = geometricJacobian(robot,qk,ee);
        qk = qk + ((Jg'/(Jg*Jg' + 1e-4*eye(6)))*e)';
    end
    Qw(k,:) = qk;
end
i1 = tB < 2; QB = zeros(numel(tB),nJ);
QB(i1,:)  = q0 + qu(tB(i1)/2).*(qS - q0);
QB(~i1,:) = interp1(tw,Qw,tB(~i1),'spline');
trB.t = tB; trB.q = QB; trB.qd = zeros(size(QB)); trB.qdd = trB.qd;
for j = 1:nJ, trB.qd(:,j) = gradient(QB(:,j),tB); trB.qdd(:,j) = gradient(trB.qd(:,j),tB); end
trajs = {trA,trB}; tnames = {'A_joint_space','B_cartesian_line'};

% =============== step tests ===============
Tst = 3; tu = (tstep:0.001:Tst)'; STEP = struct();
for c = 1:3
    ctrl_mode = RC_modes(c); use_traj = false;
    fprintf('\n===== %s : step tests =====\n',RC_names{c}); tic;
    dq = zeros(1,nJ); init_params; ho = sim(mdl,'StopTime',num2str(Tst));
    sag = arrayfun(@(i) rad2deg(ho.(sprintf('q%d',i)).Data(end) - q0(i)),1:nJ)';
    OS = zeros(nJ,1); Ts = OS; ess = OS; pk = OS; Y = zeros(numel(tu),nJ);
    for i = 1:nJ
        dq = zeros(1,nJ); dq(i) = 0.1; init_params;
        o = sim(mdl,'StopTime',num2str(Tst));
        y = getq(o,sprintf('q%d',i),tu); Y(:,i) = y;
        r1 = q0(i) + 0.1; mv = 0.1;
        OS(i) = max(0,max(y) - r1)/mv*100;                         % overshoot beyond the reference
        k = find(abs(y - r1) > 0.02*mv,1,'last');                   % 2 % band about the reference
        if isempty(k), Ts(i) = 0; elseif k == numel(tu), Ts(i) = NaN; else, Ts(i) = tu(k+1) - tstep; end
        ess(i) = r1 - y(end);
        pk(i)  = max(abs(squeeze(o.(sprintf('u%d',i)).Data)));
    end
    dq = 0.1*ones(1,nJ); init_params; ao = sim(mdl,'StopTime',num2str(Tst));
    coup = zeros(nJ,1); for i = 1:nJ, coup(i) = max(abs(Y(:,i) - getq(ao,sprintf('q%d',i),tu))); end
    R = table((1:nJ)',sag,OS,Ts,ess,pk,tau_max',coup,'VariableNames', ...
        {'J','hold_sag_deg','OS_pct','Ts_s','ess_rad','peak_tau_Nm','tau_max','coupling_rad'});
    disp(R); writetable(R,fullfile(RC_dir,['steps_' RC_names{c} '.csv']));
    STEP.(RC_names{c}) = struct('R',R,'Y',Y); fprintf('time %.0f s\n',toc);
end
dq = zeros(1,nJ);
figure('Position',[100 100 1100 750]);
for i = 1:nJ
    subplot(3,3,i); hold on; plot([tstep tstep Tst],[q0(i) q0(i)+0.1 q0(i)+0.1],'k--');
    for c = 1:3, plot(tu,STEP.(RC_names{c}).Y(:,i),'LineWidth',1.1); end
    grid on; title(sprintf('A%d',i)); xlabel('t (s)'); ylabel('rad');
    if i == 1, legend({'reference','independent joint PID','PD + gravity','computed torque'},'Location','southeast'); end
end
exportgraphics(gcf,fullfile(RC_dir,'fig_steps_compare.png'),'Resolution',300);

% =============== trajectories ===============
SUM = {}; TR = struct();
for c = 1:3
    for k = 1:2
        ctrl_mode = RC_modes(c); use_traj = true; traj = trajs{k}; init_params;
        t = traj.t; Q = traj.q; tic;
        out = sim(mdl,'StopTime',num2str(t(end)));
        Qm = zeros(numel(t),nJ); U = Qm;
        for i = 1:nJ, Qm(:,i) = getq(out,sprintf('q%d',i),t); U(:,i) = getq(out,sprintf('u%d',i),t); end
        E = Q - Qm;
        M = table((1:nJ)',sqrt(mean(E.^2))',max(abs(E))',E(end,:)',max(abs(U))',tau_max','VariableNames', ...
            {'J','rms_err_rad','max_err_rad','final_err_rad','peak_tau_Nm','tau_max'});
        writetable(M,fullfile(RC_dir,['traj_' tnames{k} '_' RC_names{c} '.csv']));
        idx = (1:10:numel(t))'; pd = zeros(numel(idx),3); pm = pd;
        for m = 1:numel(idx)
            Ta = getTransform(robot,Q(idx(m),:),ee); Tb = getTransform(robot,Qm(idx(m),:),ee);
            pd(m,:) = Ta(1:3,4)'; pm(m,:) = Tb(1:3,4)';
        end
        eee = 1e3*vecnorm(pd-pm,2,2); te = t(idx);
        if k == 2, ph = te >= 2.5 & te <= 4.5; else, ph = te <= TA; end
        fprintf('%s %-17s: tool error max %.2f mm, rms %.2f mm, during main move max %.2f mm, final %.3f mm, max joint error %.4f rad, sat %d (%.0f s)\n', ...
            RC_names{c},tnames{k},max(eee),sqrt(mean(eee.^2)),max(eee(ph)),eee(end),max(abs(E(:))),any(max(abs(U)) >= 0.999*tau_max),toc);
        SUM(end+1,:) = {RC_names{c},tnames{k},max(eee),sqrt(mean(eee.^2)),max(eee(ph)),eee(end),max(abs(E(:))),max(max(abs(U))./tau_max)}; %#ok<SAGROW>
        TR.(RC_names{c}).(tnames{k}) = struct('t',t,'Q',Q,'Qm',Qm,'U',U,'te',te,'eee',eee,'pd',pd,'pm',pm);
    end
end
use_traj = false; ctrl_mode = 0;
S = cell2table(SUM,'VariableNames',{'controller','trajectory','tool_err_max_mm','tool_err_rms_mm', ...
    'tool_err_main_move_max_mm','tool_err_final_mm','joint_err_max_rad','peak_torque_ratio'});
disp(S); writetable(S,fullfile(RC_dir,'summary_trajectories.csv'));
save(fullfile(RC_dir,'results_control_tests.mat'),'STEP','TR','S','trA','trB','Kp','Kd','Ki','bsp','Kpc','Kdc','wn');

lg = {'independent joint PID','PD + gravity','computed torque'};
for k = 1:2
    figure('Position',[100 100 900 380]); hold on;
    for c = 1:3, d = TR.(RC_names{c}).(tnames{k}); plot(d.te,d.eee,'LineWidth',1.3); end
    set(gca,'YScale','log'); grid on; xlabel('t (s)'); ylabel('tool position error (mm)'); legend(lg,'Location','northeast');
    title(['Tool tracking error, trajectory ' strrep(tnames{k},'_',' ')]);
    exportgraphics(gcf,fullfile(RC_dir,['fig_toolerr_' tnames{k} '.png']),'Resolution',300);
    for c = 1:3
        d = TR.(RC_names{c}).(tnames{k});
        figure('Position',[100 100 1100 750]);
        for i = 1:nJ
            subplot(3,3,i); plot(d.t,d.Q(:,i),'k--',d.t,d.Qm(:,i),'LineWidth',1.1); grid on;
            title(sprintf('A%d',i)); xlabel('t (s)'); ylabel('rad'); if i == 1, legend('reference','simulated','Location','best'); end
        end
        exportgraphics(gcf,fullfile(RC_dir,['fig_joints_' tnames{k} '_' RC_names{c} '.png']),'Resolution',300);
        figure('Position',[100 100 1100 750]);
        for i = 1:nJ
            subplot(3,3,i); plot(d.t,d.U(:,i),'LineWidth',1.1); grid on; yline(tau_max(i),'r:'); yline(-tau_max(i),'r:');
            title(sprintf('A%d torque',i)); xlabel('t (s)'); ylabel('N m');
        end
        exportgraphics(gcf,fullfile(RC_dir,['fig_torque_' tnames{k} '_' RC_names{c} '.png']),'Resolution',300);
    end
end
figure('Position',[100 100 800 600]); d = TR.CTC.B_cartesian_line; g = TR.IJC.B_cartesian_line;
plot3(d.pd(:,1),d.pd(:,2),d.pd(:,3),'k--',g.pm(:,1),g.pm(:,2),g.pm(:,3),d.pm(:,1),d.pm(:,2),d.pm(:,3),'LineWidth',1.4);
grid on; axis equal; xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)'); legend('planned','independent joint PID','computed torque');
title('Torch path, trajectory B'); exportgraphics(gcf,fullfile(RC_dir,'fig_path_B.png'),'Resolution',300);
close all;

function y = getq(o,name,tu)
    q = o.(name); [t,ia] = unique(q.Time);
    d = squeeze(q.Data); y = interp1(t,d(ia),tu);
end
