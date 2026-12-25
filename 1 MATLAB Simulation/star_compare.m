% star_compare.m -- draw the same star with IJC, PDG and CTC, side by side
% Run:  star_compare          (takes about 2 minutes)
% This is the figure to show the teacher: same commanded star, three controllers,
% and you can SEE the difference instead of reading it off a table.

mn = {'IJC','PDG','CTC'}; modes = [0 1 2];
R = cell(1,3); E = zeros(1,3);
for m = 1:3
    ctrl_mode = modes(m);
    star_demo;                                    % leaves pc, pm, err, dw in the workspace
    R{m} = struct('pc',pc,'pm',pm);
    E(m) = max(err(dw));
    close all;
end

figure('Position',[100 100 1250 420]);
for m = 1:3
    subplot(1,3,m);
    plot3(R{m}.pc(:,1),R{m}.pc(:,2),R{m}.pc(:,3),'k--','LineWidth',1); hold on;
    plot3(R{m}.pm(:,1),R{m}.pm(:,2),R{m}.pm(:,3),'LineWidth',1.8);
    grid on; axis equal; view(90,0);
    xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
    title(sprintf('%s — max error %.3f mm',mn{m},E(m)));
    if m == 1, legend('commanded','measured','Location','south'); end
end
sgtitle('Same star, three controllers');
exportgraphics(gcf,'fig_star_compare.png','Resolution',300);

S = table(mn',E','VariableNames',{'controller','max_path_err_mm'});
disp(S); writetable(S,'results_star_compare.csv');
fprintf('\nsaved fig_star_compare.png and results_star_compare.csv\n');
