% ik_report.m -- inverse kinematics of the iiwa on the D-H model:
% elbow angle in closed form (kinematic decoupling) + numerical solution (damped least squares)
diary off; if isfile('results_ik.txt'), delete('results_ik.txt'); end
diary('results_ik.txt');
d1 = 0.36; d3 = 0.42; d5 = 0.40; d7 = 0.126;
DH = [ 0 -pi/2 d1;  0 pi/2 0;  0 pi/2 d3;  0 -pi/2 0;  0 -pi/2 d5;  0 pi/2 0;  0 0 d7 ];

% target pose = forward kinematics of the sample pose
qt = deg2rad([0 30 0 -45 0 60 0]);
T  = dhFrames(qt,DH); Td = T(:,:,8);
fprintf('Target pose T0_7:\n'); disp(round(Td,4));

% ---- 1. closed form: wrist centre and elbow angle ----
ps = [0;0;d1];                          % shoulder centre (A1, A2, A3 meet here)
pw = Td(1:3,4) - d7*Td(1:3,3);          % wrist centre (A5, A6, A7 meet here)
L  = norm(pw - ps);
th4 = acosd((L^2 - d3^2 - d5^2)/(2*d3*d5));
fprintf('Wrist centre [%.4f %.4f %.4f] m, shoulder-wrist distance %.4f m\n',pw,L);
fprintf('Elbow angle theta4 = +/- %.4f deg\n',th4);

% ---- 2. numerical: damped least squares on the geometric Jacobian ----
q = deg2rad([10 20 10 -30 10 40 10]);   % initial guess
lambda2 = 1e-4;
for it = 1:200
    Tc = dhFrames(q,DH); Tc = Tc(:,:,8);
    ep = Td(1:3,4) - Tc(1:3,4);
    Re = Td(1:3,1:3)*Tc(1:3,1:3)';
    eo = 0.5*[Re(3,2)-Re(2,3); Re(1,3)-Re(3,1); Re(2,1)-Re(1,2)];
    e  = [ep; eo];                      % same order as the Jacobian rows: [linear; angular]
    if norm(e) < 1e-10, break; end
    J = jacDH(q,DH);
    q = q + (J'*((J*J' + lambda2*eye(6))\e))';
end
fprintf('Numerical IK: %d iterations, error norm %.2e\n',it-1,norm(e));
fprintf('Solution (deg): %s\n',mat2str(rad2deg(q),5));
fprintf('Given    (deg): %s\n',mat2str(rad2deg(qt),5));
Tc = dhFrames(q,DH); fprintf('Pose reached by the solution:\n'); disp(round(Tc(:,:,8),4));
diary off;

function T = dhFrames(q,DH)
    T = zeros(4,4,8); T(:,:,1) = eye(4);
    for i = 1:7, T(:,:,i+1) = T(:,:,i)*dhA(DH(i,1),DH(i,2),DH(i,3),q(i)); end
end
function A = dhA(a,al,d,th)
    ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
    A = [ct -st*ca st*sa a*ct; st ct*ca -ct*sa a*st; 0 sa ca d; 0 0 0 1];
end
function J = jacDH(q,DH)
    T = dhFrames(q,DH); pe = T(1:3,4,8); J = zeros(6,7);
    for i = 1:7, J(:,i) = [cross(T(1:3,3,i),pe-T(1:3,4,i)); T(1:3,3,i)]; end
end
