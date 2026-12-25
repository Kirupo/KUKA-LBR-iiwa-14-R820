% dynamics_report.m -- M(q), C(q,qd)qd and g(q) of the iiwa, from the Simscape model
diary off; if isfile('results_dynamics.txt'), delete('results_dynamics.txt'); end
diary('results_dynamics.txt');
init_params; mdl = 'AssemMain'; load_system(mdl);
robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
q = q0; qd = [0.3 -0.2 0.2 0.4 -0.3 0.2 0.1]; qdd = [0.1 0.2 -0.1 0.3 0.1 -0.2 0.05];
M = massMatrix(robot,q); G = gravityTorque(robot,q); Cqd = velocityProduct(robot,q,qd);
fprintf('Mass matrix M(q0) in kg m^2:\n'); disp(round(M,4));
fprintf('symmetric: %d | positive definite: %d | eigenvalues %s\n',norm(M-M.')<1e-9,all(eig(M)>0),mat2str(eig(M).',3));
fprintf('Gravity vector g(q0) in N m:      %s\n',mat2str(G,4));
fprintf('Coriolis term C(q,qd)*qd in N m:  %s\n',mat2str(Cqd,4));
tau = inverseDynamics(robot,q,qd,qdd); tau2 = (M*qdd.').' + Cqd + G;
fprintf('Check tau = M*qdd + C*qd + g: tau %s, max difference %.2e\n',mat2str(tau,4),max(abs(tau-tau2)));
figure; imagesc(M); colorbar; axis equal tight; title('Mass matrix M(q_0)'); xlabel('joint'); ylabel('joint');
exportgraphics(gcf,'fig_mass_matrix.png','Resolution',300);
a = linspace(-pi/2,pi/2,181); g2 = zeros(size(a));
for k = 1:numel(a), qq = q0; qq(2) = a(k); gg = gravityTorque(robot,qq); g2(k) = gg(2); end
figure; plot(rad2deg(a),g2,'LineWidth',1.5); grid on; xlabel('A2 angle (deg)'); ylabel('gravity torque on A2 (N m)');
title('Gravity torque on the shoulder joint vs its angle'); exportgraphics(gcf,'fig_gravity_vs_A2.png','Resolution',300);
diary off;