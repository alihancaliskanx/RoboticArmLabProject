function T = pose_rotx(a)
% POSE_ROTX  Homogeneous transform of a rotation about the x axis.
%   T = pose_rotx(a)
%   Input:
%     a  rotation angle, rad
%   Output:
%     T  4x4 homogeneous transform (no translation)
c = cos(a);
s = sin(a);
T = [1 0 0 0; 0 c -s 0; 0 s c 0; 0 0 0 1];
end
