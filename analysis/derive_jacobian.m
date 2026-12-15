function J_sym = derive_jacobian(cfg)
% DERIVE_JACOBIAN  Symbolic geometric Jacobian of the Epson C8 with the paint gun.
%   J_sym = derive_jacobian(cfg)
%   Input:
%     cfg    struct from project_config (tool pose cfg.robots.painter.toolPose)
%   Output:
%     J_sym  6 x 6 symbolic Jacobian in q1..q6 (rad), base frame, at the TCP,
%            rows [v (m/s); w (rad/s)] per joint rate (rad/s)
%   Writes <root>/jacobian_analytic.m with matlabFunction, replaces the
%   generated comment with the input/output/unit description and renames the
%   generated input in1 to q (accepting a row or a column).
q = sym('q', [6 1], 'real');
% sym() turns pi multiples, 0.05, 0.45, sqrt(3)/2 and 1/2 into exact values.
MDH = sym(epson_c8_mdh());
T_tool = sym(cfg.robots.painter.toolPose);
J_sym = jacobian_geometric(q, MDH, T_tool);

fileName = fullfile(cfg.root, 'jacobian_analytic.m');
matlabFunction(J_sym, 'File', fileName, 'Vars', {q}, 'Outputs', {'J'});

header = {
    '% JACOBIAN_ANALYTIC  Geometric Jacobian of the Epson C8 at the paint gun TCP.'
    '%   J = jacobian_analytic(q)'
    '%   Input:'
    '%     q  MDH joint angles [q1 ... q6], 6-vector (row or column), rad (see epson_c8_mdh)'
    '%   Output:'
    '%     J  6 x 6 in the base frame, rows [v; w]: v = TCP linear velocity (m/s),'
    '%        w = angular velocity (rad/s), per joint rate (rad/s).'
    '%        Column i = [z_i x (p_tool - p_i); z_i].'
    '%   Generated with the Symbolic Math Toolbox (matlabFunction) by'
    '%   analysis/derive_jacobian.m from epson_c8_mdh and the paint gun TCP.'
    '%   Regenerate instead of editing by hand.'};
lines = splitlines(fileread(fileName));
body = find(~startsWith(strtrim(lines), '%') & strtrim(lines) ~= "", 2);
code = strrep(lines(body(2):end), 'in1(', 'q(');
lines = [{'function J = jacobian_analytic(q)'}; header; {''}; {'q = q(:);'}; code];
fid = fopen(fileName, 'w');
fprintf(fid, '%s\n', lines{:});
fclose(fid);
end
