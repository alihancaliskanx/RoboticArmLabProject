function [MDH, sense, residual, T_base] = rdk_mdh_from_frames(robot)
% RDK_MDH_FROM_FRAMES  Modified DH table of a RoboDK robot, read from its link frames.
%   [MDH, sense, residual, T_base] = rdk_mdh_from_frames(robot)
%   Input:
%     robot     RobolinkItem of a revolute 6-axis robot
%   Outputs:
%     MDH       N x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%               theta_offset_i (rad)] of the frames robot.JointPoses returns
%               at zero joints
%     sense     N x 1 of +1/-1: direction in which frame i turns about its own
%               z axis when RoboDK joint i increases
%     residual  largest element difference between each measured link
%               transform and the transform rebuilt from its MDH row (m or -);
%               near zero only if RoboDK's frames follow the MDH convention
%     T_base    4x4 pose (m) of the model's internal base frame in the robot
%               base reference; RoboDK's Epson C8 has Rz(+90 deg) here, which
%               epson_c8_mdh folds into theta_offset_1 = pi/2
%   Each link transform inv(P_{i-1}) * P_i equals
%   Rx(alpha) * Tx(a) * Rz(theta) * Tz(d) =
%     [ct, -st, 0, a; st*ca, ct*ca, -sa, -sa*d; st*sa, ct*sa, ca, ca*d; 0 0 0 1].
n = numel(robot.Joints());
P = robot.JointPoses(zeros(1, n));
P = cellfun(@pose_rdk2si, P, 'UniformOutput', false);
T_base = P{1};

MDH = zeros(n, 4);
residual = 0;
for i = 1:n
    T = P{i} \ P{i + 1};
    alpha = atan2(-T(2, 3), T(3, 3));
    a = T(1, 4);
    theta = atan2(-T(1, 2), T(1, 1));
    d = -T(2, 4) * sin(alpha) + T(3, 4) * cos(alpha);
    MDH(i, :) = [alpha, a, d, theta];
    rebuilt = mdh_frames(0, MDH(i, :));
    residual = max(residual, max(abs(rebuilt(:) - T(:))));
end

sense = zeros(n, 1);
step = 10;
for i = 1:n
    jointsDeg = zeros(1, n);
    jointsDeg(i) = step;
    Pi = robot.JointPoses(jointsDeg);
    R = P{i + 1}(1:3, 1:3)' * Pi{i + 1}(1:3, 1:3);
    turn = atan2d(R(2, 1), R(1, 1));
    if abs(abs(turn) - step) > 1e-6
        error('rdk_mdh_from_frames:notAboutZ', 'Frame %d does not turn about its own z axis.', i);
    end
    sense(i) = sign(turn);
end
end
