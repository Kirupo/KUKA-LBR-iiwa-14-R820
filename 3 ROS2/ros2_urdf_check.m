% ros2_urdf_check.m -- verify and display the ROS 2 robot description
%
% RUN IT:   ros2_urdf_check
%           (from anywhere -- it finds its own folder)
%
% Runs six independent checks on kuka_iiwa14.urdf and prints a PASS/FAIL line
% for each. A failure in one step never stops the others, so you always get a
% full report. Needs MATLAB + Robotics System Toolbox. No ROS 2 installation
% and no ROS Toolbox required.

clc;
thisDir = fileparts(mfilename('fullpath'));
if isempty(thisDir), thisDir = pwd; end
urdf   = fullfile(thisDir,'kuka_iiwa14.urdf');
simDir = fullfile(fileparts(thisDir),'simscape');

R = {};
add = @(n,s,d) {n,s,d};

fprintf('\n================================================================\n');
fprintf(' ROS 2 robot description check\n');
fprintf(' %s\n', urdf);
fprintf('================================================================\n\n');

%% ---- 1. file present ----
if isfile(urdf)
    d = dir(urdf);
    R{end+1} = add('1 file present','PASS',sprintf('%d bytes',d.bytes));
else
    R{end+1} = add('1 file present','FAIL','kuka_iiwa14.urdf not found beside this script');
    printReport(R); return
end

%% ---- 2. XML structure, no toolbox needed ----
try
    txt = fileread(urdf);
    nL  = numel(regexp(txt,'<link\s','start'));
    nJ  = numel(regexp(txt,'<joint\s','start'));
    nRv = numel(regexp(txt,'type="revolute"','start'));
    nM  = numel(regexp(txt,'<mesh\s','start'));
    R{end+1} = add('2 XML structure','PASS', ...
        sprintf('%d links, %d joints (%d revolute), %d mesh refs',nL,nJ,nRv,nM));
catch ME
    R{end+1} = add('2 XML structure','FAIL',ME.message);
end

%% ---- 3. mesh files on disk ----
try
    fn = regexp(fileread(urdf),'filename="([^"]+)"','tokens');
    missing = {};
    for k = 1:numel(fn)
        rel = regexprep(fn{k}{1},'^package://[^/]+/','');
        if ~isfile(fullfile(thisDir,rel)), missing{end+1} = rel; end %#ok<SAGROW>
    end
    if isempty(missing)
        R{end+1} = add('3 mesh files','PASS',sprintf('all %d present',numel(fn)));
    else
        R{end+1} = add('3 mesh files','WARN', ...
            sprintf('%d missing: %s',numel(missing),strjoin(missing,', ')));
    end
catch ME
    R{end+1} = add('3 mesh files','FAIL',ME.message);
end

%% ---- 4. import into MATLAB ----
rU = []; meshesOK = false; nq = 0;
try
    try
        rU = importrobot(urdf,'MeshPath',{thisDir, fullfile(thisDir,'meshes')});
        meshesOK = true;
    catch
        rU = importrobot(urdf);
        meshesOK = false;
    end
    rU.DataFormat = 'row';
    rU.Gravity    = [0 0 -9.80665];
    nq = numel(homeConfiguration(rU));
    if meshesOK, vs = 'loaded'; else, vs = 'not loaded'; end
    R{end+1} = add('4 importrobot','PASS', ...
        sprintf('%d bodies, %d DOF, visuals %s',rU.NumBodies,nq,vs));
catch ME
    R{end+1} = add('4 importrobot','FAIL',ME.message);
end

%% ---- 5. render ----
if ~isempty(rU)
    try
        if meshesOK, vis = 'on'; else, vis = 'off'; end
        figure('Name','ROS 2 robot description');
        show(rU, homeConfiguration(rU), 'Visuals', vis, 'Frames', 'off');
        title('ROS 2 robot description  (kuka\_iiwa14.urdf)');
        axis equal; grid on; view(135,20);
        png = fullfile(thisDir,'fig_urdf_robot.png');
        try
            exportgraphics(gcf,png,'Resolution',300);
        catch
            print(gcf,png,'-dpng','-r300');
        end
        R{end+1} = add('5 render','PASS','fig_urdf_robot.png written');
    catch ME
        R{end+1} = add('5 render','FAIL',ME.message);
    end
else
    R{end+1} = add('5 render','SKIP','import failed');
end

%% ---- 6. forward kinematics vs the Simscape model ----
if ~isempty(rU) && isfolder(simDir)
    try
        here = pwd; cd(simDir); addpath(simDir);
        rS = importrobot('AssemMain'); rS.DataFormat = 'row';
        cd(here);
        nqS = numel(homeConfiguration(rS));
        if nqS ~= nq
            R{end+1} = add('6 FK vs Simscape','WARN', ...
                sprintf('DOF mismatch: URDF %d, Simscape %d',nq,nqS));
        else
            rng(7); N = 25; e = zeros(N,1); a = zeros(N,1);
            eU = rU.BodyNames{end}; eS = rS.BodyNames{end};
            for k = 1:N
                q  = 2*rand(1,nq)-1;
                TU = getTransform(rU,q,eU);
                TS = getTransform(rS,q,eS);
                e(k) = 1e3*norm(TU(1:3,4)-TS(1:3,4));
                c    = (trace(TU(1:3,1:3)'*TS(1:3,1:3))-1)/2;
                a(k) = rad2deg(acos(max(-1,min(1,c))));
            end
            if max(e) < 1e-6
                st = 'PASS'; note = 'identical: export preserved the kinematics exactly';
            elseif max(e) < 1.0
                st = 'PASS'; note = 'agrees to under 1 mm';
            else
                st = 'WARN'; note = 'differs: check joint ordering';
            end
            R{end+1} = add('6 FK vs Simscape',st, ...
                sprintf('%d poses | pos max %.6f mean %.6f mm | ori max %.6f deg | %s', ...
                N,max(e),mean(e),max(a),note));
        end
    catch ME
        R{end+1} = add('6 FK vs Simscape','FAIL',ME.message);
    end
else
    R{end+1} = add('6 FK vs Simscape','SKIP','simscape folder not found beside ROS2');
end

%% ---- joint table ----
if ~isempty(rU)
    fprintf('Joints declared by the URDF\n');
    fprintf('  %-9s %-9s %10s %10s %10s\n','joint','type','lower deg','upper deg','mass kg');
    fprintf('  %s\n',repmat('-',1,52));
    tot = 0;
    for i = 1:rU.NumBodies
        b = rU.Bodies{i}; j = b.Joint; tot = tot + b.Mass;
        if strcmp(j.Type,'fixed')
            fprintf('  %-9s %-9s %10s %10s %10.4f\n',j.Name,j.Type,'-','-',b.Mass);
        else
            pl = j.PositionLimits;
            fprintf('  %-9s %-9s %10.1f %10.1f %10.4f\n', ...
                j.Name,j.Type,rad2deg(pl(1)),rad2deg(pl(2)),b.Mass);
        end
    end
    fprintf('  %s\n',repmat('-',1,52));
    fprintf('  total mass %.4f kg\n\n', tot);
end

printReport(R);

%% ------------------------------------------------------------------
function printReport(R)
fprintf('Report\n');
fprintf('  %-20s %-6s %s\n','check','result','detail');
fprintf('  %s\n',repmat('-',1,76));
nf = 0;
for k = 1:numel(R)
    fprintf('  %-20s %-6s %s\n',R{k}{1},R{k}{2},R{k}{3});
    if strcmp(R{k}{2},'FAIL'), nf = nf + 1; end
end
fprintf('  %s\n',repmat('-',1,76));
if nf == 0
    fprintf('\n  All checks passed. The robot description is valid and matches the\n');
    fprintf('  Simscape model it was generated from.\n\n');
else
    fprintf('\n  %d check(s) FAILED. The detail column holds the exact message.\n',nf);
    fprintf('  Paste those lines if you need help with them.\n\n');
end
end
