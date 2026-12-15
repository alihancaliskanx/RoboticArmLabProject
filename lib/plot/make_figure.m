function fig = make_figure()
% MAKE_FIGURE  Create a figure for report plots.
%   fig = make_figure()
%   Output:
%     fig  figure handle; visible only in the MATLAB desktop, light theme so
%          exported images have a white background
fig = figure('Visible', matlab.lang.OnOffSwitchState(usejava('desktop')));
% The Theme property exists from R2025a; older releases are light already.
if isprop(fig, 'Theme')
    fig.Theme = 'light';
end
end
