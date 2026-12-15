function J = jacobian_numeric_robodk(robot, q, jointSense)
% JACOBIAN_NUMERIC_ROBODK  Geometric Jacobian built from RoboDK's link frames.
%   J = jacobian_numeric_robodk(robot, q, jointSense)
%   Inputs:
%     robot       RobolinkItem of the robot, active tool = TCP of interest
%     q           MDH joint angles, N-vector, rad
%     jointSense  N-vector of +1/-1, q_MDH = jointSense .* q_RoboDK
%   Output:
%     J           6 x N in the robot base frame at the TCP, rows [v; w]
%                 (m/s and rad/s per rad/s), with respect to the MDH joints.
%                 Column i = [z_i x (p_tool - p_i); z_i], where z_i and p_i
%                 are the z axis and origin of RoboDK link frame i
%                 (robot.JointPoses) and p_tool comes from robot.PoseTool.
%   RoboDK's link frames coincide with the MDH frames of epson_c8_mdh, so no
%   column needs a sign change; jointSense only converts q for RoboDK.
n = numel(q);
P = robot.JointPoses(joints_mdh2rdk(q, jointSense));
P = cellfun(@pose_rdk2si, P, 'UniformOutput', false);
T_tool = pose_rdk2si(robot.PoseTool());
p_tool = P{n + 1} * T_tool;
p_tool = p_tool(1:3, 4);

J = zeros(6, n);
for i = 1:n
    z = P{i + 1}(1:3, 3);
    p = P{i + 1}(1:3, 4);
    J(:, i) = [cross(z, p_tool - p); z];
end
end
