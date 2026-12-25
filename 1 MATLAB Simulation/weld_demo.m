% weld_demo.m -- move the welding tool to ANY target (position + orientation)
% EDIT the 'cases' table, then run:  weld_demo      (set use_I = false first for PD)
mdl = 'AssemMain'; load_system(mdl);
if ~exist('use_I','var'), use_I = true; end
init_params; nJ = 7;
if use_I, md = 'PID'; else, md = 'PD'; end
qu = @(u) 10*u.^3 - 15*u.^4 + 6*u.^5;

% ---- targets: [dx dy dz (m)   roll pitch yaw (deg)]  relative to a reference tool pose ----
cases = [ 0.05  0.00  0.00    0  0   0;      % case 1: 5 cm further in x
          0.00  0.10 -0.05    0  0   0;      % case 2: a different spot
          0.05 -0.10  0.00    0  0  30 ];    % case 3: different spot AND tool turned 30 deg
Tmove = 3; Tend = 9;                          % move time / total time (s)

robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
ee = robot.BodyNames{end};
qS = q0; qS([2 4 6]) = [-0.5 -0.9 0.6];       % well-bent pose, away from singularities
Tref = getTransform(robot,qS,ee);
lim = deg2rad([170 120 170 120 170 120 175]); % iiwa 14 joint limits

% ---- forward kinematics demo ----
T0 = getTransform(robot,q0,ee);
fprintf('FK(q0): tool at [%.1f %.1f %.1f] mm, yaw-pitch-roll %s deg\n', 1e3*T0(1:3,4), mat2str(rad2deg(rotm2eul(T0(1:3,1:3),'ZYX')),3));
fprintf('FK(qS): tool at [%.1f %.1f %.1f] mm  (reference pose for the cases)\n', 1e3*Tref(1:3,4));

ik = inverseKinematics('RigidBodyTree',robot);
rng(2); res = [];
for c = 1:size(cases,1)
    Td = Tref;
    Td(1:3,4)   = Tref(1:3,4) + cases(c,1:3)';
    Td(1:3,1:3) = Tref(1:3,1:3) * eul2rotm(deg2rad(cases(c,[6 5 4])),'ZYX');
    % multi-start inverse kinematics, keep the best solution inside the joint limits
    best = []; bestErr = inf;
    seeds = [qS; q0; qS + 0.3*randn(30,nJ)];
    for s = 1:size(seeds,1)
        [qs,info] = ik(ee,Td,[1 1 1 1 1 1],seeds(s,:));
        if all(abs(qs) <= lim) && info.PoseErrorNorm < bestErr
            best = qs; bestErr = info.PoseErrorNorm;
        end
    end
    if isempty(best) || bestErr > 1e-3
        fprintf('Case %d: target NOT reachable (best pose error %.3g). Change the numbers.\n',c,bestErr); continue;
    end
    % simulate: quintic joint-space move from the CAD start pose to the IK solution
    t = (0:0.001:Tend)'; Q = q0 + qu(min(t/Tmove,1)).*(best - q0);
    use_traj = true; traj = struct('t',t,'q',Q);
    out = sim(mdl,'StopTime',num2str(Tend)); use_traj = false;
    qm = arrayfun(@(i) out.(sprintf('q%d',i)).Data(end),1:nJ);
    Tm = getTransform(robot,qm,ee);
    perr = 1e3*norm(Tm(1:3,4) - Td(1:3,4));
    oerr = rad2deg(acos(max(-1,min(1,(trace(Td(1:3,1:3)'*Tm(1:3,1:3))-1)/2))));
    fprintf('Case %d [%s]: target [%.1f %.1f %.1f] mm | reached error %.2f mm, orientation error %.2f deg\n', ...
        c, md, 1e3*Td(1,4), 1e3*Td(2,4), 1e3*Td(3,4), perr, oerr);
    fprintf('        joint angles (deg): %s\n', mat2str(rad2deg(best),4));
    res(end+1,:) = [c cases(c,:) rad2deg(best) perr oerr]; %#ok<SAGROW>

    idx = 1:50:numel(t); pm = zeros(numel(idx),3); pd = pm;
    for k = 1:numel(idx)
        qq = arrayfun(@(i) getq(out,sprintf('q%d',i),t(idx(k))),1:nJ);
        Tk = getTransform(robot,qq,ee);         pm(k,:) = Tk(1:3,4)';
        Tk = getTransform(robot,Q(idx(k),:),ee); pd(k,:) = Tk(1:3,4)';
    end
    figure; plot3(pd(:,1),pd(:,2),pd(:,3),'k--',pm(:,1),pm(:,2),pm(:,3),'LineWidth',1.5); hold on;
    plot3(Td(1,4),Td(2,4),Td(3,4),'rp','MarkerSize',12,'MarkerFaceColor','r'); grid on; axis equal;
    legend('planned path','measured path','weld target'); xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
    title(sprintf('Weld case %d (%s): error %.1f mm, %.1f deg',c,md,perr,oerr));
    exportgraphics(gcf,sprintf('fig_weld_%s_case%d.png',md,c),'Resolution',300);
end
if ~isempty(res)
    vn = [{'case','dx_m','dy_m','dz_m','roll_deg','pitch_deg','yaw_deg'}, ...
          arrayfun(@(i) sprintf('q%d_deg',i),1:nJ,'UniformOutput',false), {'pos_err_mm','ori_err_deg'}];
    W = array2table(res,'VariableNames',vn); disp(W);
    writetable(W,sprintf('results_weld_%s.csv',md));
end

function y = getq(o, name, tu)
    q = o.(name); [t, ia] = unique(q.Time);
    d = squeeze(q.Data); y = interp1(t, d(ia), tu);
end