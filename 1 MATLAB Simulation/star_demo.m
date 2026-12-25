% star_demo.m -- trace a five-pointed star with the welding tool
%
% RUN IT LIKE THIS (pick the controller first):
%     ctrl_mode = 2; star_demo        % 2 = computed torque  (clean star)
%     ctrl_mode = 0; star_demo        % 0 = independent joint (wobbly star)
%     ctrl_mode = 1; star_demo        % 1 = PD + gravity
%
% Geometry: a pentagram in the base y-z plane, centred on the same well-bent
% reference pose that run_trajectory.m uses for its Cartesian line.
% Strokes are drawn in the order 1-3-5-2-4-1, each one starting and ending at
% rest, because a star corner is a direction reversal.

mdl = 'AssemMain'; load_system(mdl);
if ~exist('ctrl_mode','var'), ctrl_mode = 2; end
RC = ctrl_mode;                                      % what the user asked for
mn = {'IJC','PDG','CTC'};
use_traj = false; use_I = true; use_ff = true; dq = zeros(1,7); ctrl_mode = 0;
init_params; nJ = 7;

robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
ee = robot.BodyNames{end};
global CC; CC.robot = robot;                         % needed by central_law.m for modes 1 and 2
qu = @(u) 10*u.^3 - 15*u.^4 + 6*u.^5;                % quintic blend: zero vel and acc at both ends

% ---------- 1. star geometry ----------
qS = q0; qS([2 4 6]) = [-0.5 -0.9 0.6];              % away from singularities
T0 = getTransform(robot,qS,ee);
cS = T0(1:3,4); R0 = T0(1:3,1:3);                    % centre, and tool orientation held fixed
r  = 0.08;                                           % star radius (m) -- shrink if IK complains
kk  = [0 2 4 1 3 0];                                 % pentagram stroke order
ang = deg2rad(90 + 72*kk);                           % 144 deg between consecutive corners
P   = cS + [zeros(1,6); r*cos(ang); r*sin(ang)];     % 3x6, lies in the y-z plane
fprintf('Star centre [%.1f %.1f %.1f] mm | radius %.0f mm | base y-z plane\n',1e3*cS,1e3*r);

% ---------- 2. timing ----------
Tapp = 2.0; Thold = 0.5; Tstroke = 1.2; Tfin = 0.5;
Tdraw = 5*Tstroke; Tend = Tapp + Thold + Tdraw + Tfin;

% ---------- 3. Cartesian star -> joint angles (damped least squares, seeded) ----------
dtw = 0.02; twd = (0:dtw:Tdraw)';
Qd = zeros(numel(twd),nJ); Pdes = zeros(numel(twd),3);
qk = qS; smin = inf; ikerr = 0;
for k = 1:numel(twd)
    u  = min(twd(k)/Tstroke,5);
    sg = min(floor(u)+1,5);                          % which of the 5 strokes
    s  = qu(min(u-(sg-1),1));                        % how far along it
    pd = P(:,sg) + s*(P(:,sg+1)-P(:,sg));
    Pdes(k,:) = pd';
    Td = [R0 pd; 0 0 0 1];
    for it = 1:40
        Tc = getTransform(robot,qk,ee);
        ep = Td(1:3,4) - Tc(1:3,4);
        Re = Td(1:3,1:3)*Tc(1:3,1:3)';
        eo = 0.5*[Re(3,2)-Re(2,3); Re(1,3)-Re(3,1); Re(2,1)-Re(1,2)];
        e  = [eo; ep];                               % geometricJacobian order: [angular; linear]
        if norm(e) < 1e-9, break; end
        Jg = geometricJacobian(robot,qk,ee);
        qk = qk + ((Jg'/(Jg*Jg' + 1e-4*eye(6)))*e)';
    end
    Qd(k,:) = qk; ikerr = max(ikerr,norm(e));
    smin = min(smin,min(svd(geometricJacobian(robot,qk,ee))));
end
qStart = Qd(1,:);
jump = max(max(abs(diff(Qd))));
fprintf('Worst IK residual %.2e | largest joint step %.4f rad per %.0f ms | smallest sing. value %.4f\n', ...
    ikerr, jump, 1e3*dtw, smin);
assert(ikerr < 1e-4, 'star does not fit the workspace -- reduce r');
assert(jump  < 0.15, 'joint jump too large -- increase Tstroke or reduce r');

% ---------- 4. full reference: approach, hold, draw, hold ----------
t = (0:0.001:Tend)';
i1 = t <  Tapp;
i2 = t >= Tapp              & t <  Tapp+Thold;
i3 = t >= Tapp+Thold        & t <= Tapp+Thold+Tdraw;
i4 = t >  Tapp+Thold+Tdraw;
Q = zeros(numel(t),nJ);
Q(i1,:) = q0 + qu(t(i1)/Tapp).*(qStart - q0);        % joint-space move onto corner 1
Q(i2,:) = repmat(qStart,sum(i2),1);
Q(i3,:) = interp1(twd,Qd,t(i3)-Tapp-Thold,'pchip');  % the star itself
Q(i4,:) = repmat(Qd(end,:),sum(i4),1);

% ---------- 5. CHECK THE COMMANDED PATH BEFORE SIMULATING ----------
figure; plot3(Pdes(:,1),Pdes(:,2),Pdes(:,3),'k-','LineWidth',2); hold on;
plot3(P(1,:),P(2,:),P(3,:),'ro','MarkerFaceColor','r','MarkerSize',7);
grid on; axis equal; view(90,0);
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
title('Commanded star path -- if this is not a star, stop here');
exportgraphics(gcf,'fig_star_commanded.png','Resolution',300);

% ---------- 6. simulate ----------
fprintf('Simulating %.1f s with %s ...\n',Tend,mn{RC+1});
ctrl_mode = RC; use_traj = true; traj = struct('t',t,'q',Q); init_params;
out = sim(mdl,'StopTime',num2str(Tend));
use_traj = false; ctrl_mode = 0;

% ---------- 7. measure what the tool actually did ----------
Qm = zeros(numel(t),nJ); TAU = Qm;
for i = 1:nJ
    Qm(:,i)  = getq(out,sprintf('q%d',i),t);
    TAU(:,i) = getq(out,sprintf('tau%d',i),t);
end
idx = 1:20:numel(t); pm = zeros(numel(idx),3); pc = pm;
for k = 1:numel(idx)
    Tk = getTransform(robot,Qm(idx(k),:),ee); pm(k,:) = Tk(1:3,4)';
    Tk = getTransform(robot,Q(idx(k),:),ee);  pc(k,:) = Tk(1:3,4)';
end
err = 1e3*vecnorm(pc-pm,2,2);
dw  = t(idx) >= Tapp+Thold;                          % score the drawing phase only
fprintf('\n--- STAR RESULT (%s) ---\n',mn{RC+1});
fprintf('path error during drawing: max %.4f mm, RMS %.4f mm\n',max(err(dw)),sqrt(mean(err(dw).^2)));
fprintf('peak torque %%: %s\n',mat2str(round(100*max(abs(TAU))./tau_max,1)));

% ---------- 8. the figure that matters ----------
figure; plot3(pc(:,1),pc(:,2),pc(:,3),'k--','LineWidth',1); hold on;
plot3(pm(:,1),pm(:,2),pm(:,3),'LineWidth',1.8);
grid on; axis equal; view(90,0);
legend('commanded star','measured path','Location','best');
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
title(sprintf('Star traced with %s: max path error %.3f mm',mn{RC+1},max(err(dw))));
exportgraphics(gcf,sprintf('fig_star_%s.png',mn{RC+1}),'Resolution',300);

T = table(t(idx),err,'VariableNames',{'t_s','path_err_mm'});
writetable(T,sprintf('results_star_%s.csv',mn{RC+1}));
fprintf('saved fig_star_%s.png and results_star_%s.csv\n',mn{RC+1},mn{RC+1});

function y = getq(o,name,tu)
    q = o.(name); [tt,ia] = unique(q.Time);
    d = squeeze(q.Data); y = interp1(tt,d(ia),tu);
end
