% demo_simulink.m -- the "press play and the robot moves" demo
%
% RUN IT LIKE THIS:
%     demo_simulink                  % independent joint control (default)
%     ctrl_mode = 2; demo_simulink   % computed torque
%
% Commands all seven joints to step to a new pose, opens Mechanics Explorer so
% the arm is visibly animated, and plots commanded vs measured angle per joint.
% Use this right after you show the SolidWorks -> Simscape import.

mdl = 'AssemMain'; load_system(mdl);
if ~exist('ctrl_mode','var'), ctrl_mode = 0; end
RC = ctrl_mode; mn = {'IJC','PDG','CTC'};

% ---- set up a visible move ----
use_traj = false; use_I = true; use_ff = true;
dq = deg2rad([30 -20 30 -30 40 -30 45]);      % all seven joints, clearly visible
ctrl_mode = 0; init_params; nJ = 7;

% ---- the rigid-body model central_law.m needs for modes 1 and 2 ----
robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
global CC; CC.robot = robot;

% ---- re-apply the controller the user asked for, then run ----
ctrl_mode = RC; init_params;
try, set_param(mdl,'SimMechanicsOpenEditorOnUpdate','on'); catch, end
fprintf('\nRunning %s | step of %s deg on A1..A7 | 5 s\n', mn{RC+1}, mat2str(round(rad2deg(dq))));
out = sim(mdl,'StopTime','5');
use_traj = false; ctrl_mode = 0;

% ---- did it actually move? ----
fprintf('\n   joint   start(deg)    end(deg)    moved(deg)\n');
for i = 1:nJ
    d = squeeze(out.(sprintf('q%d',i)).Data);
    fprintf('     A%d   %9.2f   %9.2f   %9.2f\n', i, rad2deg(d(1)), rad2deg(d(end)), rad2deg(d(end)-d(1)));
end

% ---- commanded vs measured, all seven joints ----
figure('Position',[80 80 1000 680]);
for i = 1:nJ
    subplot(3,3,i);
    r = out.(sprintf('ref%d',i)); m = out.(sprintf('q%d',i));
    plot(r.Time, squeeze(r.Data), 'k--', 'LineWidth', 1); hold on;
    plot(m.Time, squeeze(m.Data), 'LineWidth', 1.4);
    grid on; title(sprintf('A%d',i)); xlabel('t (s)'); ylabel('rad');
    if i == 1, legend('commanded','measured','Location','southeast'); end
end
sgtitle(sprintf('Seven-joint step response with %s', mn{RC+1}));
exportgraphics(gcf, sprintf('fig_demo_%s.png', mn{RC+1}), 'Resolution', 300);
fprintf('\nsaved fig_demo_%s.png\n', mn{RC+1});
