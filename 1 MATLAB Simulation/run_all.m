% run_all.m -- step tests + metrics + trajectories; results filed by mode
if ~exist('which_modes','var'), which_modes = 1:2; end
modes = {'PD',false; 'PID',true};
for m = which_modes
    use_I = modes{m,2};
    fprintf('\n===== MODE %s =====\n', modes{m,1});
    run_tests; analyze_results; run_trajectory;
    d = ['results_' modes{m,1}]; if ~exist(d,'dir'), mkdir(d); end
    movefile('results_*.csv',d); movefile('results_*.mat',d); movefile('fig_*.png',d);
    save(fullfile(d,'gains_used.mat'),'Kp','Kd','Ki','g0','use_I');
    close all;
end
fprintf('\nDONE. Folders: results_PD and results_PID\n');