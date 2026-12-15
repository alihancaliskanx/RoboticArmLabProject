function q = rdk_solve_ik(robot, T_tcp, T_tool, qApprox, jointSense)
% RDK_SOLVE_IK  Inverse kinematics of a TCP pose with RoboDK (robot.SolveIK).
%   q = rdk_solve_ik(robot, T_tcp, T_tool, qApprox, jointSense)
%   Inputs:
%     robot       RoboDK robot item (RobolinkItem)
%     T_tcp       TCP pose in the robot base frame, 4x4, m
%     T_tool      flange to TCP transform, 4x4, m
%     qApprox     MDH joint values near the wanted solution, N-vector, rad;
%                 RoboDK returns the solution closest to them
%     jointSense  N-vector of +1/-1, q_MDH = jointSense .* q_RoboDK
%   Output:
%     q           MDH joint values, N x 1, rad; empty when RoboDK finds no
%                 solution
%   robot.SolveIK expects the flange pose in mm, so the TCP pose is moved
%   back by T_tool and converted before the call.
flange = pose_si2rdk(T_tcp / T_tool);
jointsDeg = robot.SolveIK(flange, joints_mdh2rdk(qApprox, jointSense));
n = numel(qApprox);
if numel(jointsDeg) < n
    q = [];
else
    q = joints_rdk2mdh(jointsDeg(1:n), jointSense);
end
end
