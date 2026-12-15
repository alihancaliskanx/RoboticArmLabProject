function J = jacobian_geometric(q, MDH, T_tool, jointTypes)
% JACOBIAN_GEOMETRIC  Geometric Jacobian of a Modified DH chain at the tool centre point.
%   J = jacobian_geometric(q, MDH, T_tool, jointTypes)
%   Inputs:
%     q           joint values, N-vector; rad (revolute) or m (prismatic).
%                 Numeric or symbolic.
%     MDH         N x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%                 theta_offset_i (rad)]
%     T_tool      flange to TCP transform, 4x4, m. Default: eye(4).
%     jointTypes  char vector of 'R'/'P', one per joint, any case.
%                 Default: all 'R'.
%   Output:
%     J           6 x N, expressed in the base frame, rows [v; w]:
%                 v = linear TCP velocity (m/s), w = angular velocity (rad/s)
%                 per unit joint rate (rad/s or m/s).
%                 Revolute column:  [z_i x (p_tool - p_i); z_i]
%                 Prismatic column: [z_i; 0]
%                 z_i, p_i: axis and origin of MDH frame i (joint i acts along z_i).
n = size(MDH, 1);
if nargin < 3
    T_tool = eye(4);
end
if nargin < 4
    jointTypes = repmat('R', 1, n);
end
jointTypes = upper(char(jointTypes));

frames = mdh_frames(q, MDH, jointTypes);
T = frames(:, :, n) * T_tool;
p_tool = T(1:3, 4);

if isa(frames, 'sym')
    J = sym(zeros(6, n));
else
    J = zeros(6, n);
end
for i = 1:n
    z = frames(1:3, 3, i);
    if jointTypes(i) == 'P'
        J(:, i) = [z; 0; 0; 0];
    else
        p = frames(1:3, 4, i);
        J(:, i) = [cross(z, p_tool - p); z];
    end
end
end
