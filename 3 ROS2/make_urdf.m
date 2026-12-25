% make_urdf.m -- writes kuka_iiwa14.urdf from the Simscape model AssemMain
base   = 'C:\Users\HP\OneDrive\Desktop\Classes\AASTU\5th 1st\robotics\Introduction to Robotics 2026\Assigment\KUKA ROBOT 2024';
simDir = fullfile(base,'simscape');
outDir = fullfile(base,'ROS2');
meshScale = 0.001;                       % STL files are in mm
pkg    = 'kuka_iiwa14_description';
effort = [320 320 176 176 110 40 40];    % N*m, iiwa 14
lims   = deg2rad([170 120 170 120 170 120 175]);

cd(simDir); addpath(simDir);
init_params; dq = zeros(1,7);
robot = importrobot('AssemMain');
robot.DataFormat = 'row';
meshFiles = dir(fullfile(outDir,'meshes','*.stl'));
nm = @(s) regexprep(char(s),'[^A-Za-z0-9_]','_');

fid = fopen(fullfile(outDir,'kuka_iiwa14.urdf'),'w');
fprintf(fid,'<?xml version="1.0"?>\n<robot name="kuka_iiwa14">\n');
fprintf(fid,'  <link name="%s">\n    <visual>\n      <geometry><mesh filename="package://%s/meshes/base.stl" scale="0.001 0.001 0.001"/></geometry>\n    </visual>\n  </link>\n', nm(robot.BaseName), pkg);
nrev = 0;
fprintf('%-24s %-10s %-9s %-6s %s\n','body','joint','mass kg','mesh','axis');
for i = 1:robot.NumBodies
    b  = robot.Bodies{i};
    Tp = b.Joint.JointToParentTransform;
    Tc = b.Joint.ChildToJointTransform;
    if strcmp(char(b.Parent.Name), char(robot.BaseName))
        Tpar = eye(4);
    else
        Tpar = b.Parent.Joint.ChildToJointTransform;
    end
    To = Tpar*Tp;                                 % joint origin in parent URDF link frame
    Rc = Tc(1:3,1:3);
    m  = b.Mass;  c = b.CenterOfMass(:);
    v  = b.Inertia;
    Ib = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
    Ic = Ib - m*((c'*c)*eye(3) - c*c');           % shift to the COM
    if any(eig((Ic+Ic')/2) <= 0), Ic = Ib; end
    IL = Rc*Ic*Rc';
    cL = Rc*c + Tc(1:3,4);
    meshNames = {'link_1.stl','link_2.stl','link_3.stl','link_4.stl','link_5.stl','link_6.stl','link_7.stl','Welder.stl'}; mesh = meshNames{i};
    fprintf(fid,'  <link name="%s">\n', nm(b.Name));
    if m > 0
        fprintf(fid,'    <inertial>\n      <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>\n      <mass value="%.6f"/>\n', cL, m);
        fprintf(fid,'      <inertia ixx="%.8g" ixy="%.8g" ixz="%.8g" iyy="%.8g" iyz="%.8g" izz="%.8g"/>\n    </inertial>\n', IL(1,1),IL(1,2),IL(1,3),IL(2,2),IL(2,3),IL(3,3));
    end
    if ~isempty(mesh)
        rpy = fliplr(rotm2eul(Rc,'ZYX'));
        fprintf(fid,'    <visual>\n      <origin xyz="%.6f %.6f %.6f" rpy="%.6f %.6f %.6f"/>\n', Tc(1:3,4), rpy);
        fprintf(fid,'      <geometry><mesh filename="package://%s/meshes/%s" scale="%g %g %g"/></geometry>\n    </visual>\n', pkg, mesh, meshScale,meshScale,meshScale);
    end
    fprintf(fid,'  </link>\n');
    jt = char(b.Joint.Type);
    rpyo = fliplr(rotm2eul(To(1:3,1:3),'ZYX'));
    axisStr = '';
    if strcmp(jt,'revolute')
        nrev = nrev + 1;
        pl = b.Joint.PositionLimits;
        if ~all(isfinite(pl)) || diff(pl) <= 0
            k = min(nrev,7); pl = [-lims(k) lims(k)];
        end
        axisStr = sprintf('%.6f %.6f %.6f', b.Joint.JointAxis);
        fprintf(fid,'  <joint name="%s" type="revolute">\n', nm(b.Joint.Name));
    else
        fprintf(fid,'  <joint name="%s" type="fixed">\n', nm(b.Joint.Name));
    end
    fprintf(fid,'    <parent link="%s"/>\n    <child link="%s"/>\n', nm(b.Parent.Name), nm(b.Name));
    fprintf(fid,'    <origin xyz="%.6f %.6f %.6f" rpy="%.6f %.6f %.6f"/>\n', To(1:3,4), rpyo);
    if strcmp(jt,'revolute')
        fprintf(fid,'    <axis xyz="%s"/>\n', axisStr);
        fprintf(fid,'    <limit lower="%.6f" upper="%.6f" effort="%g" velocity="2.0"/>\n', pl(1), pl(2), effort(min(nrev,7)));
    end
    fprintf(fid,'  </joint>\n');
    fprintf('%-24s %-10s %-9.4f %-6s %s\n', char(b.Name), jt, m, string(~isempty(mesh)), axisStr);
end
fprintf(fid,'</robot>\n'); fclose(fid);
fprintf('\nWrote %s\n', fullfile(outDir,'kuka_iiwa14.urdf'));

function f = findMesh(name, files)
    f = '';
    n = lower(regexprep(name,'[^A-Za-z0-9]',''));
    for k = 1:numel(files)
        s = lower(regexprep(files(k).name(1:end-4),'[^A-Za-z0-9]',''));
        if contains(s,n) || contains(n,s), f = files(k).name; return; end
    end
end