function T = pose_trans(p)
% POSE_TRANS  Homogeneous transform of a pure translation.
%   T = pose_trans(p)
%   Input:
%     p  translation [x y z], 3-vector, m
%   Output:
%     T  4x4 homogeneous transform (rotation part is identity)
T = eye(4);
T(1:3, 4) = p(:);
end
