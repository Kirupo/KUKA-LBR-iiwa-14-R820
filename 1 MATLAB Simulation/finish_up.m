% finish_up.m -- last runs for the report: weld targets with two controllers + pictures of the model
FU_log = 'finish_up_log.txt'; diary off; if isfile(FU_log), delete(FU_log); end; diary(FU_log);
mdl = 'AssemMain'; load_system(mdl); FU_dir = 'results_final'; if ~exist(FU_dir,'dir'), mkdir(FU_dir); end
use_traj = false; use_I = true; use_ff = true; dq = zeros(1,7); ctrl_mode = 0; init_params;
FU_robot = importrobot(mdl); FU_robot.DataFormat = 'row'; FU_robot.Gravity = [0 0 -9.80665];
global CC; CC.robot = FU_robot;
FU_modes = [0 2]; FU_names = {'IJC','CTC'};
for FU_i = 1:2
    try
        ctrl_mode = FU_modes(FU_i); use_I = true; close all;
        fprintf('\n===== weld targets, controller %s =====\n',FU_names{FU_i});
        weld_demo;
        for FU_c = 1:3
            FU_f = sprintf('fig_weld_PID_case%d.png',FU_c);
            if isfile(FU_f), movefile(FU_f,fullfile(FU_dir,sprintf('fig_weld_%s_case%d.png',FU_names{FU_i},FU_c))); end
        end
        if isfile('results_weld_PID.csv'), movefile('results_weld_PID.csv',fullfile(FU_dir,['weld_' FU_names{FU_i} '.csv'])); end
    catch FU_err
        fprintf('weld run %s FAILED:\n%s\n',FU_names{FU_i},getReport(FU_err,'extended','hyperlinks','off'));
    end
end
ctrl_mode = 0; use_traj = false; close all;
try
    open_system(mdl);
    print(['-s' mdl],'-dpng','-r200',fullfile(FU_dir,'model_top_level.png'));
    open_system([mdl '/Subsystem']);
    print(['-s' mdl '/Subsystem'],'-dpng','-r200',fullfile(FU_dir,'model_joint1.png'));
    fprintf('model pictures saved\n');
catch FU_err
    fprintf('pictures FAILED:\n%s\n',getReport(FU_err,'extended','hyperlinks','off'));
end
fprintf('\nfinish_up done\n'); diary off;
