function jointsDeg = joints_mdh2rdk(q, jointSense)
% JOINTS_MDH2RDK  Convert MDH joint coordinates to RoboDK joint values.
%   jointsDeg = joints_mdh2rdk(q, jointSense)
%   Inputs:
%     q           joint values in the MDH model, N-vector, rad
%     jointSense  N-vector of +1/-1, q_MDH = jointSense .* q_RoboDK
%   Output:
%     jointsDeg   joint values for RoboDK (setJoints, MoveJ, SolveFK), 1 x N, deg
jointsDeg = rad2deg(jointSense(:) .* q(:))';
end
