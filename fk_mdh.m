function T = fk_mdh(q, MDH, T_tool)
% FK_MDH  Forward kinematics from a Modified DH (Craig) table.
%   T = fk_mdh(q, MDH, T_tool)
%   Inputs:
%     q       joint angles, N-vector, rad (all joints revolute)
%     MDH     N x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%             theta_offset_i (rad)]
%     T_tool  4x4 transform from the last frame (flange) to the tool centre
%             point, translation in m. Default: eye(4).
%   Output:
%     T       4x4 pose of the tool centre point in the base frame (0T_tool),
%             translation in m
if nargin < 3
    T_tool = eye(4);
end
frames = mdh_frames(q, MDH);
T = frames(:, :, end) * T_tool;
end
