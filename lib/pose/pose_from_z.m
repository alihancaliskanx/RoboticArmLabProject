function T = pose_from_z(p, zDir, xHint)
% POSE_FROM_Z  Pose with a given position, z axis and approximate x axis.
%   T = pose_from_z(p, zDir, xHint)
%   Inputs:
%     p      origin, 3-vector, m
%     zDir   direction of the z axis, 3-vector (normalised here)
%     xHint  direction for the x axis; its component along z is removed
%   Output:
%     T      4x4 homogeneous transform, translation in m
z = zDir(:) / norm(zDir);
x = xHint(:) - (xHint(:)' * z) * z;
x = x / norm(x);
T = [x, cross(z, x), z, p(:); 0 0 0 1];
end
