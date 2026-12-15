function q = joints_rdk2mdh(jointsDeg, jointSense)
% JOINTS_RDK2MDH  Convert RoboDK joint values to MDH joint coordinates.
%   q = joints_rdk2mdh(jointsDeg, jointSense)
%   Inputs:
%     jointsDeg   joint values as RoboDK reports them, N-vector, deg
%     jointSense  N-vector of +1/-1, q_MDH = jointSense .* q_RoboDK
%   Output:
%     q           joint values in the MDH model, N x 1, rad
q = jointSense(:) .* deg2rad(jointsDeg(:));
end
