function rdk_play(robot, Q, jointSense, Ts)
% RDK_PLAY  Show a joint trajectory on the RoboDK robot.
%   rdk_play(robot, Q, jointSense, Ts)
%   Inputs:
%     robot       RoboDK robot item (RobolinkItem)
%     Q           N x M MDH joint values, rad, one column per sample
%     jointSense  N-vector of +1/-1, q_MDH = jointSense .* q_RoboDK
%     Ts          pause between samples, s
%   Each column is sent with robot.setJoints followed by pause(Ts). The call
%   and the rendering add to the pause, so the playback is slower than the
%   planned motion and a recorded video does not show the real speed.
for k = 1:size(Q, 2)
    robot.setJoints(joints_mdh2rdk(Q(:, k), jointSense));
    pause(Ts);
end
end
