function save_figure(fig, fileName)
% SAVE_FIGURE  Export a report figure as an image.
%   save_figure(fig, fileName)
%   Inputs:
%     fig       figure handle from make_figure
%     fileName  output image path (char), e.g. results/task1_frames.png
%   The figure stays open in the MATLAB desktop and is closed otherwise.
exportgraphics(fig, fileName, 'Resolution', 200);
if ~usejava('desktop')
    close(fig);
end
end
