% init_params.m -- KUKA LBR iiwa 14 R820, joints A1..A7
% Controller selection (set before running a script, default 0):
%   ctrl_mode = 0  independent joint control: PID per joint + per-joint reference feedforward
%   ctrl_mode = 1  centralized: PD + gravity compensation
%   ctrl_mode = 2  centralized: computed torque (inverse dynamics control)
if ~exist('smiData','var'), AssemMain_DataFile; end
order = [2 1 3 4 5 6 7];
q0 = deg2rad(arrayfun(@(k) smiData.RevoluteJoint(k).Rz.Pos, order));  % rad

% Default step: a visible move on all seven joints, so simply pressing Run in
% Simulink animates the arm instead of holding it still at q0.
% Every script that needs a different step sets dq itself before calling this.
if ~exist('dq','var') || numel(dq)~=7, dq = deg2rad([30 -20 30 -30 40 -30 45]); end   % step size (rad)
tstep = 0.5;                                                  % step time (s)

Kp = [250 300 100  80  20  10  2];
Kd = [ 45  56  19  15   4   2  0.4];
Ki = zeros(1,7);  g0 = zeros(1,7);
wn = 2*pi*[1.5 1.5 2 2 3 3 3];                   % design bandwidth of each joint loop (rad/s)
bsp = 1;                                         % set-point weight on the P term (1 = plain PID)
if isfile('gains.mat')
    G = load('gains.mat');
    if numel(G.Kp)==7, Kp = G.Kp; Kd = G.Kd; end
    if isfield(G,'Ki') && numel(G.Ki)==7, Ki = G.Ki; end
    if isfield(G,'g0') && numel(G.g0)==7, g0 = G.g0; end
    if isfield(G,'wn') && numel(G.wn)==7, wn = G.wn; end
    if isfield(G,'bsp'), bsp = G.bsp; end
end
if ~exist('use_I','var'), use_I = true; end      % true = PID, false = PD only
if ~use_I, Ki = zeros(1,7); bsp = 1; end
tau_max = [320 320 176 176 110 40 40];           % N*m

if ~exist('ctrl_mode','var'), ctrl_mode = 0; end
if ~exist('use_ff','var'), use_ff = true; end    % reference feedforward in trajectory mode
wc  = 2*pi*2.5;                                  % computed-torque error dynamics: 2.5 Hz, critically damped
Kpc = wc^2*ones(1,7);  Kdc = 2*wc*ones(1,7);
Jhat = Kp./wn.^2;                                % inertia each joint loop was designed for (kg m^2)

% ---- reference signals (step mode by default, trajectory mode if use_traj) ----
if ~exist('use_traj','var'), use_traj = false; end
if use_traj
    tt = traj.t(:);  Qr = traj.q;
    Qd = zeros(size(Qr)); Qdd = Qd;
    if isfield(traj,'qd'),  Qd  = traj.qd;  else, for j = 1:7, Qd(:,j)  = gradient(Qr(:,j),tt); end, end
    if isfield(traj,'qdd'), Qdd = traj.qdd; else, for j = 1:7, Qdd(:,j) = gradient(Qd(:,j),tt); end, end
    ttc = tt;
else
    tt  = [0; tstep; tstep; 10];
    Qr  = [q0; q0; q0+dq; q0+dq];
    Qd  = zeros(4,7); Qdd = zeros(4,7);
    ttc = [0; tstep; tstep+1e-6; 10];            % strictly increasing copy for the central controller
end
for j = 1:7
    eval(sprintf('refdata%d = [tt Qr(:,%d)];', j, j));
    ffj = -Kp(j)*(1-bsp)*(Qr(:,j)-q0(j));                       % set-point weighting of the P term
    if use_traj && use_ff                                       % per-joint reference feedforward
        ffj = ffj + Kp(j)*(1-bsp)*(Qr(:,j)-q0(j)) + Kd(j)*Qd(:,j) + Jhat(j)*Qdd(:,j);
    end
    eval(sprintf('ffdata%d = [tt ffj];', j));
end

% ---- data for the central controller (central_law.m) ----
% (CC.robot, the rigid-body model, is set by the script that runs the central modes;
%  it cannot be built here because the model itself calls init_params when it compiles)
global CC
CC.mode = ctrl_mode; CC.t = ttc; CC.q = Qr; CC.qd = Qd; CC.qdd = Qdd;
CC.Kp = Kp; CC.Kd = Kd; CC.Kpc = Kpc; CC.Kdc = Kdc;
