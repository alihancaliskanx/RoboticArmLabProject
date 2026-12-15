function T = pose_roty(a)
% POSE_ROTY  Homogeneous transform of a rotation about the y axis.
%   T = pose_roty(a)
%   Input:
%     a  rotation angle, rad
%   Output:
%     T  4x4 homogeneous transform (no translation)
c = cos(a);
s = sin(a);
T = [c 0 s 0; 0 1 0 0; -s 0 c 0; 0 0 0 1];
end
