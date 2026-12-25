function tau = central_law(u)
% central_law -- centralized joint torque law, called by the model at every time step
%   u = [t; q(1..7); qdot(1..7)]   measured joint angles (rad) and velocities (rad/s)
%   CC.mode = 1 : PD + gravity compensation   tau = Kp e + Kd edot + g(q)
%   CC.mode = 2 : computed torque             tau = M(q)(qdd_d + Kd edot + Kp e) + C(q,qd)qd + g(q)
global CC
tau = zeros(7,1);
if isempty(CC) || CC.mode == 0, return; end
if ~isfield(CC,'robot'), error('central_law: CC.robot is not set (run importrobot and store it in CC.robot)'); end
t  = min(max(u(1),CC.t(1)),CC.t(end));
q  = u(2:8).';  w = u(9:15).';
qd   = interp1(CC.t,CC.q,t);
qdd1 = interp1(CC.t,CC.qd,t);
qdd2 = interp1(CC.t,CC.qdd,t);
e = qd - q;  ed = qdd1 - w;
if CC.mode == 1
    tau = CC.Kp.*e + CC.Kd.*ed + gravityTorque(CC.robot,q);
else
    a   = qdd2 + CC.Kdc.*ed + CC.Kpc.*e;
    tau = inverseDynamics(CC.robot,q,w,a);
end
tau = tau(:);
end
