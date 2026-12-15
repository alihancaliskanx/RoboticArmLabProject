function R = axis_angle_to_rot(axis, angle)
% AXIS_ANGLE_TO_ROT  Rotation matrix from an axis and an angle (Rodrigues formula).
%   R = axis_angle_to_rot(axis, angle)
%   Inputs:
%     axis   unit rotation axis, 3-vector
%     angle  rotation angle about axis, rad
%   Output:
%     R      3x3 rotation matrix, R = I + sin(angle)*K + (1 - cos(angle))*K^2
%            with K the cross-product matrix of axis
K = [0, -axis(3), axis(2); axis(3), 0, -axis(1); -axis(2), axis(1), 0];
R = eye(3) + sin(angle) * K + (1 - cos(angle)) * (K * K);
end
