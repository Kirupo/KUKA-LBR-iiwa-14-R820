% tune_gains.m  (needs Robotics System Toolbox)
init_params;
try
    robot = importrobot('AssemMain');          % from your Simscape model
    src = 'your Simscape model';
catch
    robot = loadrobot('kukaIiwa14');           % built-in iiwa 14 (fallback)
    src = 'built-in kukaIiwa14 model';
end
robot.DataFormat = 'row';
robot.Gravity    = [0 0 -9.80665];
fprintf('Using %s\n', src);
assert(numel(homeConfiguration(robot))==7, 'Expected 7 joints');

Jmax = zeros(1,7); gmax = zeros(1,7);
for k = 1:2000
    q = q0 + (2*rand(1,7)-1)*deg2rad(60);
    M = massMatrix(robot, q);
    g = gravityTorque(robot, q);
    Jmax = max(Jmax, diag(M)');
    gmax = max(gmax, abs(g));
end

zeta = 1;
wn   = 2*pi*[1.5 1.5 2 2 3 3 3];               % target bandwidth per joint (rad/s)
Kp   = wn.^2 .* Jmax;
Kd   = 2*zeta*wn .* Jmax;

T = table((1:7)', Jmax', gmax', Kp', Kd', (gmax./Kp)', (0.1*Kp)', tau_max', ...
  'VariableNames',{'J','Jmax_kgm2','gravity_Nm','Kp','Kd','sag_rad','step_torque_Nm','tau_max'});
disp(T);
save('gains.mat','Kp','Kd');