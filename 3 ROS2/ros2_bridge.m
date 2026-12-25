% ros2_bridge.m -- publish the simulated iiwa's joint states on a real ROS 2 topic
%
% RUN IT:   ros2_bridge
%           (from anywhere -- it finds its own folder)
%
% Streams the Simscape plant's measured joint angles on /joint_states as
% sensor_msgs/JointState. MATLAB's ROS Toolbox ships its own ROS 2 middleware,
% so this needs no separate ROS 2 installation.
%
% Every stage is checked and reported separately, so if something is missing you
% get told which thing and why, not a stack trace. If ROS Toolbox is absent the
% script says so and stops -- it does not pretend to have published anything.

clc;
thisDir = fileparts(mfilename('fullpath'));
if isempty(thisDir), thisDir = pwd; end
simDir = fullfile(fileparts(thisDir),'simscape');
nJ = 7;

fprintf('\n================================================================\n');
fprintf(' ROS 2 joint-state bridge\n');
fprintf('================================================================\n\n');

%% ---- 1. is ROS Toolbox here? ----
hasROS = ~isempty(which('ros2node')) && ~isempty(which('ros2publisher'));
fprintf('  ROS Toolbox            : %s\n', pf(hasROS));
if ~hasROS
    fprintf('\n  ROS Toolbox is not available in this MATLAB installation, so no\n');
    fprintf('  ROS 2 node can be started from here.\n\n');
    fprintf('  What still works and is worth showing:\n');
    fprintf('    ros2_urdf_check    validates the robot description and renders it\n');
    fprintf('    package.xml, CMakeLists.txt, launch/display.launch.py\n');
    fprintf('                       drop into a ROS 2 workspace and run:\n');
    fprintf('                       ros2 launch kuka_iiwa14_description display.launch.py\n\n');
    return
end

%% ---- 2. is the plant here? ----
hasSim = isfolder(simDir) && isfile(fullfile(simDir,'AssemMain.slx'));
fprintf('  Simscape plant         : %s\n', pf(hasSim));

%% ---- 3. get a joint trajectory to publish ----
t = []; Q = [];
if hasSim
    try
        here = pwd; cd(simDir); addpath(simDir);
        mdl = 'AssemMain'; load_system(mdl);
        use_traj = false; use_I = true; use_ff = true; ctrl_mode = 0;
        dq = deg2rad([30 -20 30 -30 40 -30 45]);
        init_params;
        fprintf('  simulating 5 s ...\n');
        out = sim(mdl,'StopTime','5');
        t = out.q1.Time;
        Q = zeros(numel(t),nJ);
        for i = 1:nJ
            qi = out.(sprintf('q%d',i));
            [tu,ia] = unique(qi.Time);
            di = squeeze(qi.Data);
            Q(:,i) = interp1(tu, di(ia), t, 'linear', 'extrap');
        end
        cd(here);
        fprintf('  plant data             : PASS  (%d samples, %.1f s)\n',numel(t),t(end));
    catch ME
        try, cd(here); catch, end
        fprintf('  plant data             : FAIL  %s\n', ME.message);
        t = []; Q = [];
    end
end

% fall back to a synthetic sweep so the ROS 2 half can still be demonstrated
if isempty(Q)
    fprintf('  plant data             : using a synthetic sweep instead\n');
    t = (0:0.001:5)';
    s = 10*(t/5).^3 - 15*(t/5).^4 + 6*(t/5).^5;
    Q = s .* deg2rad([30 -20 30 -30 40 -30 45]);
end

%% ---- 4. resample to the publish rate ----
rate_hz = 50; dt = 1/rate_hz;
tp = (t(1):dt:t(end))';
Qp = interp1(t,Q,tp);
fprintf('  publish rate           : %d Hz, %d messages\n', rate_hz, numel(tp));

%% ---- 5. node, publisher, loop-back subscriber ----
node = []; pub = []; sub = [];
try
    node = ros2node('/iiwa_matlab_bridge');
    pub  = ros2publisher(node,'/joint_states','sensor_msgs/JointState');
    fprintf('  node + publisher       : PASS  (/joint_states)\n');
catch ME
    fprintf('  node + publisher       : FAIL  %s\n', ME.message);
    fprintf('\n  Could not start a ROS 2 node. Paste the message above if you\n');
    fprintf('  need help with it.\n\n');
    return
end

global ROS2_RX; ROS2_RX = [];                                       %#ok<GVMIS>
try
    sub = ros2subscriber(node,'/joint_states','sensor_msgs/JointState', @rxcb);
    fprintf('  loop-back subscriber   : PASS\n');
catch
    fprintf('  loop-back subscriber   : WARN  (publisher still works)\n');
end

names = cell(1,nJ);
for i = 1:nJ, names{i} = sprintf('Joint%d',i); end

msg = ros2message(pub);
try
    msg.name = names;
catch
    msg.name = string(names);
end
msg.velocity = zeros(nJ,1);
msg.effort   = zeros(nJ,1);

%% ---- 6. stream ----
fprintf('\n  publishing. watch it elsewhere with:   ros2 topic echo /joint_states\n\n');
useRate = ~isempty(which('rateControl'));
if useRate, r = rateControl(rate_hz); end
sent = 0;
for k = 1:numel(tp)
    msg.header.stamp.sec     = int32(floor(tp(k)));
    msg.header.stamp.nanosec = uint32((tp(k)-floor(tp(k)))*1e9);
    msg.position = Qp(k,:)';
    try
        send(pub,msg); sent = sent + 1;
    catch ME
        fprintf('  send failed at sample %d: %s\n',k,ME.message); break
    end
    if mod(k,rate_hz) == 0
        fprintf('    t = %4.1f s   A1..A7 (deg) = %s\n', tp(k), ...
            mat2str(round(rad2deg(Qp(k,:))),4));
    end
    if useRate, waitfor(r); else, pause(dt); end
end
fprintf('\n  messages sent          : %d of %d\n', sent, numel(tp));

%% ---- 7. did anything receive it? ----
pause(0.4);
if ~isempty(ROS2_RX)
    p = double(ROS2_RX.position(:)');
    fprintf('  loop-back received     : PASS\n');
    fprintf('    joint names          : %s\n', strjoin(cellstr(string(ROS2_RX.name)),', '));
    fprintf('    last position (deg)  : %s\n', mat2str(round(rad2deg(p)),4));
    fprintf('\n  The topic is live and carrying real joint data.\n');
else
    fprintf('  loop-back received     : no message captured (publisher still ran)\n');
end

clear sub pub node
clear global ROS2_RX
fprintf('\n  node shut down.\n\n');

%% ------------------------------------------------------------------
function s = pf(b)
if b, s = 'PASS'; else, s = 'MISSING'; end
end

function rxcb(msg)
global ROS2_RX                                                      %#ok<GVMIS>
ROS2_RX = msg;
end
