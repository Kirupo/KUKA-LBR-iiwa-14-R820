% add_central_control.m -- run ONCE on AssemMain.slx (safe to re-run)
% Adds to every joint: a switch between the joint's own PID torque and a central torque,
% a feedforward torque input, and a log of the applied torque.
% Adds at the top level: the central controller (collects all q and qdot, calls central_law.m).
load_system('simulink');
mdl = 'AssemMain'; load_system(mdl); order = [2 1 3 4 5 6 7];
subs = find_system(mdl,'SearchDepth',1,'BlockType','SubSystem');
for n = 1:numel(subs)
    sp  = subs{n};
    rev = find_system(sp,'SearchDepth',1,'RegExp','on','Name','^Revolute\d*$');
    if isempty(rev), continue; end
    tok = regexp(get_param(rev{1},'PositionTargetValue'),'\((\d+)\)','tokens','once');
    J   = find(order == str2double(tok{1})); if isempty(J), continue; end
    if ~isempty(find_system(sp,'SearchDepth',1,'Name','C_switch'))
        fprintf('J%d already has the central-control switch\n',J); continue;
    end
    try
        sm = find_system(sp,'SearchDepth',1,'RegExp','on','BlockType','^Sum$','Name','Torque$');
        pf = find_system(sp,'SearchDepth',1,'RegExp','on','Name','PositionFeedback$');
        vf = find_system(sp,'SearchDepth',1,'RegExp','on','Name','VelocityFeedback$');
        sumN = get_param(sm{1},'Name'); pfN = get_param(pf{1},'Name'); vfN = get_param(vf{1},'Name');
        p = get_param(sm{1},'Position');

        % 1) switch between own torque and central torque, in front of the saturation
        delete_line(sp,[sumN '/1'],'Sat/1');
        add_block('built-in/From',[sp '/C_from'],'GotoTag',sprintf('tauC%d',J), ...
            'Position',[p(1)+80 p(2)-60 p(1)+140 p(2)-40]);
        add_block('built-in/Constant',[sp '/C_mode'],'Value','ctrl_mode', ...
            'Position',[p(1)+80 p(2)-25 p(1)+140 p(2)-5]);
        add_block('built-in/Switch',[sp '/C_switch'],'Criteria','u2 >= Threshold','Threshold','0.5', ...
            'Position',[p(1)+180 p(2)-45 p(1)+210 p(2)+25]);
        add_line(sp,'C_from/1','C_switch/1','autorouting','on');
        add_line(sp,'C_mode/1','C_switch/2','autorouting','on');
        add_line(sp,[sumN '/1'],'C_switch/3','autorouting','on');
        add_line(sp,'C_switch/1','Sat/1','autorouting','on');

        % 2) measured angle and velocity sent to the central controller
        add_block('built-in/Goto',[sp '/C_goto_q'],'GotoTag',sprintf('qm%d',J),'TagVisibility','global', ...
            'Position',[p(1)-250 p(2)+200 p(1)-190 p(2)+220]);
        add_block('built-in/Goto',[sp '/C_goto_w'],'GotoTag',sprintf('wm%d',J),'TagVisibility','global', ...
            'Position',[p(1)-250 p(2)+240 p(1)-190 p(2)+260]);
        add_line(sp,[pfN '/1'],'C_goto_q/1','autorouting','on');
        add_line(sp,[vfN '/1'],'C_goto_w/1','autorouting','on');

        % 3) feedforward torque input of the joint's own controller
        set_param(sm{1},'Inputs','+-++');
        add_block('simulink/Sources/From Workspace',[sp '/FF_torque'], ...
            'VariableName',sprintf('ffdata%d',J),'SampleTime','0', ...
            'Interpolate','on','OutputAfterFinalValue','Holding final value', ...
            'Position',[p(1)-120 p(2)+70 p(1)-60 p(2)+100]);
        add_line(sp,'FF_torque/1',[sumN '/4'],'autorouting','on');

        % 4) log of the torque really applied (after the saturation)
        add_block('simulink/Sinks/To Workspace',[sp sprintf('/log_u%d',J)], ...
            'VariableName',sprintf('u%d',J),'SaveFormat','Timeseries','SampleTime','-1', ...
            'Position',[p(1)+260 p(2)+200 p(1)+320 p(2)+220]);
        add_line(sp,'Sat/1',sprintf('log_u%d/1',J),'autorouting','on');
        fprintf('J%d done (%s)\n',J,sp);
    catch ME
        fprintf(2,'J%d FAILED in %s: %s\n',J,sp,ME.message);
    end
end

% ---- central controller at the top level ----
if isempty(find_system(mdl,'SearchDepth',1,'Name','CC_law'))
    x0 = -1500; y0 = 300;
    add_block('built-in/Clock',[mdl '/CC_clock'],'Position',[x0 y0 x0+30 y0+20]);
    add_block('built-in/Mux',[mdl '/CC_mux'],'Inputs','15','Position',[x0+220 y0 x0+225 y0+600]);
    add_line(mdl,'CC_clock/1','CC_mux/1','autorouting','on');
    for j = 1:7
        add_block('built-in/From',sprintf('%s/CC_q%d',mdl,j),'GotoTag',sprintf('qm%d',j), ...
            'Position',[x0 y0+40*j x0+60 y0+40*j+20]);
        add_line(mdl,sprintf('CC_q%d/1',j),sprintf('CC_mux/%d',1+j),'autorouting','on');
        add_block('built-in/From',sprintf('%s/CC_w%d',mdl,j),'GotoTag',sprintf('wm%d',j), ...
            'Position',[x0 y0+280+40*j x0+60 y0+280+40*j+20]);
        add_line(mdl,sprintf('CC_w%d/1',j),sprintf('CC_mux/%d',8+j),'autorouting','on');
    end
    src = {'built-in/MATLABFcn','simulink/User-Defined Functions/Interpreted MATLAB Function', ...
           'simulink/User-Defined Functions/MATLAB Fcn'}; ok = false;
    for k = 1:numel(src)
        try
            add_block(src{k},[mdl '/CC_law'],'Position',[x0+300 y0+270 x0+420 y0+330]); ok = true; break;
        catch
        end
    end
    assert(ok,'could not add the Interpreted MATLAB Function block');
    set_param([mdl '/CC_law'],'MATLABFcn','central_law(u)','OutputDimensions','7');
    add_line(mdl,'CC_mux/1','CC_law/1','autorouting','on');
    add_block('built-in/Demux',[mdl '/CC_demux'],'Outputs','7','Position',[x0+480 y0+150 x0+485 y0+450]);
    add_line(mdl,'CC_law/1','CC_demux/1','autorouting','on');
    for j = 1:7
        add_block('built-in/Goto',sprintf('%s/CC_tau%d',mdl,j),'GotoTag',sprintf('tauC%d',j), ...
            'TagVisibility','global','Position',[x0+560 y0+110+40*j x0+620 y0+130+40*j]);
        add_line(mdl,sprintf('CC_demux/%d',j),sprintf('CC_tau%d/1',j),'autorouting','on');
    end
    fprintf('Central controller added at the top level\n');
else
    fprintf('Central controller already present\n');
end
save_system(mdl);
