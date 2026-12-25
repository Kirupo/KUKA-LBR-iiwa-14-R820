% export_model_pictures.m -- diagrams and code for the report
mdl = 'AssemMain'; load_system(mdl); open_system(mdl); order = [2 1 3 4 5 6 7];
if ~exist('report_figs','dir'), mkdir('report_figs'); end
print(['-s' mdl],'-dpng','-r200',fullfile('report_figs','model_top_level.png'));
subs = find_system(mdl,'SearchDepth',1,'BlockType','SubSystem');
for n = 1:numel(subs)
    sp  = subs{n};
    rev = find_system(sp,'SearchDepth',1,'RegExp','on','Name','^Revolute\d*$');
    if isempty(rev)
        tag = ['sub_' regexprep(get_param(sp,'Name'),'\W','_')];
    else
        tok = regexp(get_param(rev{1},'PositionTargetValue'),'\((\d+)\)','tokens','once');
        tag = sprintf('joint%d_controller', find(order == str2double(tok{1})));
    end
    try, print(['-s' sp],'-dpng','-r200',fullfile('report_figs',[tag '.png']));
    catch ME, fprintf(2,'%s: %s\n',tag,ME.message); end
end
if ~exist('report_code','dir'), mkdir('report_code'); end
names = {'init_params','tune_gains','run_tests','analyze_results','run_trajectory','weld_demo', ...
         'run_all','apply_joint_settings','swap_reference_blocks','fix_converters','add_integral_action'};
for i = 1:numel(names), copyfile([names{i} '.m'],'report_code'); end
fprintf('Done: see report_figs and report_code\n');