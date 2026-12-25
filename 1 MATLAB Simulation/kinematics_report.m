% kinematics_report.m -- D-H table, forward kinematics, Jacobian, singularities, CAD check
diary off; if isfile('results_kinematics.txt'), delete('results_kinematics.txt'); end
diary('results_kinematics.txt');
init_params; mdl = 'AssemMain'; load_system(mdl);
robot = importrobot(mdl); robot.DataFormat = 'row'; robot.Gravity = [0 0 -9.80665];
ee = robot.BodyNames{end};

% ---- 1. standard D-H table, A_i = Rz(theta) Tz(d) Tx(a) Rx(alpha) ----
d1 = 0.36; d3 = 0.42; d5 = 0.40; d7 = 0.126;
DH = [ 0 -pi/2 d1;  0 pi/2 0;  0 pi/2 d3;  0 -pi/2 0;  0 -pi/2 d5;  0 pi/2 0;  0 0 d7 ];
DHt = table((1:7)', DH(:,1)*1e3, rad2deg(DH(:,2)), DH(:,3)*1e3, zeros(7,1), ...
    'VariableNames',{'Link','a_mm','alpha_deg','d_mm','theta_offset_deg'});
disp(DHt); writetable(DHt,'results_DH_table.csv');

% ---- 2. CAD offsets from the data file ----
ID = string({smiData.RigidTransform.ID});
zOf = @(n) smiData.RigidTransform(find(ID==n,1)).translation(3);
zA2 = zOf("B[link 1-1:-:link 2-1]"); zA4 = zOf("B[link 3-1:-:link 4-1]"); zA6 = zOf("B[link 5-1:-:link 6-1]");
fprintf('CAD joint heights: A2 %.1f mm, A4 %.1f mm, A6 %.1f mm\n',zA2,zA4,zA6);
fprintf('-> d1 = %.1f, d3 = %.1f, d5 = %.1f mm (D-H table: 360, 420, 400)\n',zA2,zA4-zA2,zA6-zA4);

% ---- 3. forward kinematics examples ----
qs = [q0; zeros(1,7); [0 pi/6 0 -pi/4 0 pi/3 0]];
nm = {'start pose q0','zero pose (arm straight up)','sample pose [0 30 0 -45 0 60 0] deg'};
for k = 1:3
    Tk = dhFrames(qs(k,:),DH); fprintf('\nT0_7 for the %s:\n',nm{k}); disp(round(Tk(:,:,8),4));
end

% ---- 4. Jacobian and singularities ----
for k = 1:3
    J = jacDH(qs(k,:),DH); sv = svd(J);
    fprintf('\nJacobian (6x7) for the %s:\n',nm{k}); disp(round(J,4));
    fprintf('singular values %s | rank %d | manipulability %.4g\n',mat2str(sv',4),rank(J,1e-9),sqrt(det(J*J.')));
end

% ---- 5. check the D-H model against the CAD (rigid-body tree of the Simscape model) ----
rng(3); K = 40; Q = q0 + (2*rand(K,7)-1)*deg2rad(60);
mov = {}; for k = 1:numel(robot.Bodies), if strcmp(robot.Bodies{k}.Joint.Type,'revolute'), mov{end+1} = robot.Bodies{k}; end, end %#ok<SAGROW>
assert(numel(mov)==7,'expected 7 revolute joints');
AX = zeros(3,7,K); PC = zeros(3,K);
for k = 1:K
    for i = 1:7
        Tj = getTransform(robot,Q(k,:),mov{i}.Parent.Name)*mov{i}.Joint.JointToParentTransform;
        AX(:,i,k) = Tj(1:3,1:3)*mov{i}.Joint.JointAxis(:);
    end
    Tt = getTransform(robot,Q(k,:),ee); PC(:,k) = Tt(1:3,4);
end
Rz = @(a)[cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
best = inf;
for ir = 1:4
    Rb = Rz(90*(ir-1));
    for code = 0:127
        s = 1 - 2*double(bitget(code,1:7)); err = 0;
        for k = 1:10
            Tk = dhFrames(s.*Q(k,:),DH);
            for i = 1:7, err = err + 1 - s(i)*(AX(:,i,k).'*(Rb*Tk(1:3,3,i))); end
        end
        if err < best, best = err; sB = s; RbB = Rb; end
    end
end
angErr = 0;
for k = 1:K
    Tk = dhFrames(sB.*Q(k,:),DH);
    for i = 1:7, angErr = max(angErr, acosd(min(1,max(-1,sB(i)*(AX(:,i,k).'*(RbB*Tk(1:3,3,i))))))); end
end
Aeq = zeros(3*K,6); beq = zeros(3*K,1); P7 = zeros(3,K);
for k = 1:K
    Tk = dhFrames(sB.*Q(k,:),DH); p7 = Tk(1:3,4,8); R7 = Tk(1:3,1:3,8);
    Aeq(3*k-2:3*k,:) = [eye(3), RbB*R7]; beq(3*k-2:3*k) = PC(:,k) - RbB*p7; P7(:,k) = p7;
end
x = Aeq\beq; res = reshape(Aeq*x-beq,3,K); e_mm = 1e3*sqrt(sum(res.^2,1));
fprintf('\nD-H model vs CAD, %d random poses:\n  joint-axis directions agree within %.4f deg\n',K,angErr);
fprintf('  tool position residual: max %.4f mm, mean %.4f mm\n',max(e_mm),mean(e_mm));
fprintf('  fitted base offset [%.1f %.1f %.1f] mm, tool offset in flange frame [%.1f %.1f %.1f] mm\n',1e3*x(1:3),1e3*x(4:6));
pm = reshape(Aeq*x-beq,3,K) + PC - 0; %#ok<NASGU>
figure; plot3(PC(1,:),PC(2,:),PC(3,:),'ko'); hold on; pr = PC - res; plot3(pr(1,:),pr(2,:),pr(3,:),'r.');
grid on; axis equal; legend('CAD tool point','D-H model'); xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
title('Forward kinematics: D-H model vs CAD'); exportgraphics(gcf,'fig_DH_validation.png','Resolution',300);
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