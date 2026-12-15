function T = pose_rotz(a)
% POSE_ROTZ  Homogeneous transform of a rotation about the z axis.
%   T = pose_rotz(a)
%   Input:
%     a  rotation angle, rad
%   Output:
%     T  4x4 homogeneous transform (no translation)
c = cos(a);
s = sin(a);
T = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
end
