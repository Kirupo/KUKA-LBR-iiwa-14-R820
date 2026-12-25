% Display the archived star comparison without rerunning or writing files.
root = fileparts(fileparts(mfilename('fullpath')));
imageFile = fullfile(root,'2 Results','Simulation','fig_star_compare.png');
assert(isfile(imageFile),'Update root to the project folder.');
figure('Name','Same star, three controllers','NumberTitle','off','Color','w');
image(imread(imageFile));
axis image off
set(gca,'Position',[0 0 1 1]);
set(gcf,'WindowState','maximized');
