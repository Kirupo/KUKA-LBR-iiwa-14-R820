% fix_all.m -- one command: update the model, retune, run every test. Log: fix_all_log.txt
FA_log = 'fix_all_log.txt'; diary off; if isfile(FA_log), delete(FA_log); end; diary(FA_log);
fprintf('fix_all started %s, MATLAB %s\n',datestr(now),version); FA_t = tic; close all;
clear global CC
if ~isfile('AssemMain_backup_before_central.slx'), copyfile('AssemMain.slx','AssemMain_backup_before_central.slx'); fprintf('model backed up\n'); end
FA_steps = {'add_central_control','retune_pid','ik_report','run_control_tests'};
if exist('FA_only','var'), FA_steps = FA_only; end
for FA_i = 1:numel(FA_steps)
    fprintf('\n################ %s ################\n',FA_steps{FA_i});
    try
        run(FA_steps{FA_i});
        diary(FA_log); fprintf('---- %s finished OK (%.0f s since start)\n',FA_steps{FA_i},toc(FA_t));
    catch FA_err
        diary(FA_log); fprintf('---- %s FAILED:\n%s\n',FA_steps{FA_i},getReport(FA_err,'extended','hyperlinks','off'));
    end
end
fprintf('\nfix_all finished, total %.0f s\n',toc(FA_t)); diary off;
