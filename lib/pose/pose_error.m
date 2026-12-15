function [dPos, dAng] = pose_error(Ta, Tb)
% POSE_ERROR  Position and orientation difference between two poses.
%   [dPos, dAng] = pose_error(Ta, Tb)
%   Inputs:
%     Ta, Tb  4x4 homogeneous transforms in the same frame and length unit
%   Outputs:
%     dPos  distance between the two origins, same length unit as the input
%     dAng  angle of the rotation Ra' * Rb, rad, in [0, pi]
dPos = norm(Ta(1:3, 4) - Tb(1:3, 4));
R = Ta(1:3, 1:3)' * Tb(1:3, 1:3);
% atan2 stays accurate for small angles, where acos of the trace loses precision.
skew = [R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)];
dAng = atan2(norm(skew) / 2, (trace(R) - 1) / 2);
end
