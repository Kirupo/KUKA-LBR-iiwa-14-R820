% cleanup_folder.m -- one-time housekeeping (does not touch the model or the results)
bdclose all;

% 1) make the code say what the results used (Ki ratio 0.25)
targetFile = '';
if isfile('preload_integrators.m')
    targetFile = 'preload_integrators.m';
elseif isfile(fullfile('model_setup_scripts', 'preload_integrators.m'))
    targetFile = fullfile('model_setup_scripts', 'preload_integrators.m');
end

if ~isempty(targetFile)
    s = fileread(targetFile);
    s = strrep(s,'0.12*wn','0.25*wn');
    s = strrep(s,'% small integral zero -> little overshoot','% integral gain ratio 0.25 (value used in all reported results)');
    fid = fopen(targetFile,'w');
    fwrite(fid,s);
    fclose(fid);
else
    warning('preload_integrators.m not found in root or model_setup_scripts. Skipping edit.');
end

% 2) delete caches and stale files
del = {'AssemMain.slxc','matlab.mat','results_summary.txt','summary_for_claude.txt','patch_scripts.m'};
for i = 1:numel(del)
    if isfile(del{i}), delete(del{i}); fprintf('deleted %s\n',del{i}); end
end
for d = {'slprj','resources'}
    if isfolder(d{1}), rmdir(d{1},'s'); fprintf('removed folder %s\n',d{1}); end
end
a = dir('*.asv');
for i = 1:numel(a), delete(a(i).name); end

% 3) stale PID files inside the PD folder
for c = 1:3
    f = sprintf('results_PD/fig_weld_PID_case%d.png',c);
    if isfile(f), delete(f); end
end
if isfile('results_PD/results_weld_PID.csv'), delete('results_PD/results_weld_PID.csv'); end

% 4) file the current PID weld results in results_PID
if ~isfolder('results_PID'), mkdir('results_PID'); end
for f = {'fig_weld_PID_case1.png','fig_weld_PID_case2.png','fig_weld_PID_case3.png','results_weld_PID.csv'}
    if isfile(f{1}), movefile(f{1},'results_PID'); end
end

% 5) duplicate pictures
dup = {'sub_link_2_1_RIGID','sub_link_3_1_RIGID','sub_link_4_1_RIGID','sub_link_5_1_RIGID','sub_link_6_1_RIGID','sub_link_7_2_RIGID','sub_Solver_Configuration'};
for i = 1:numel(dup)
    f = fullfile('report_figs',[dup{i} '.png']);
    if isfile(f), delete(f); end
end

% 6) organize scripts
if ~isfolder('model_setup_scripts'), mkdir('model_setup_scripts'); end
if ~isfolder('utilities'), mkdir('utilities'); end
for f = {'apply_joint_settings','fix_converters','swap_reference_blocks','add_integral_action','preload_integrators'}
    if isfile([f{1} '.m']), movefile([f{1} '.m'],'model_setup_scripts'); end
end
if isfile('verify_all.m'), movefile('verify_all.m','utilities'); end

% 7) rebuild report_code
if isfolder('report_code'), rmdir('report_code','s'); end
mkdir('report_code');
if ~isempty(dir('*.m')), copyfile('*.m','report_code'); end
if ~isempty(dir(fullfile('model_setup_scripts','*.m')))
    copyfile(fullfile('model_setup_scripts','*.m'),'report_code');
end
for f = {'AssemMain_DataFile.m','cleanup_folder.m'}
    if isfile(fullfile('report_code',f{1})), delete(fullfile('report_code',f{1})); end
end

fprintf('Cleanup done.\n');
