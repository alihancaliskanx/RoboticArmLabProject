function [axis, angle] = rot_to_axis_angle(R)
% ROT_TO_AXIS_ANGLE  Axis and angle of a rotation matrix.
%   [axis, angle] = rot_to_axis_angle(R)
%   Input:
%     R      3x3 rotation matrix
%   Outputs:
%     axis   unit rotation axis, 3x1 ([0; 0; 1] when the angle is zero)
%     angle  rotation angle about axis, rad, in [0, pi]
%   R = axis_angle_to_rot(axis, angle). axis * angle is the rotation vector.
skew = [R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)] / 2;
c = (trace(R) - 1) / 2;
angle = atan2(norm(skew), c);
if norm(skew) == 0 && c > 0
    axis = [0; 0; 1];
elseif angle < pi / 2
    axis = skew / norm(skew);
else
    % skew = sin(angle) * axis loses precision near pi; the symmetric part
    % (R + R')/2 = c*I + (1 - c)*axis*axis' does not.
    S = ((R + R') / 2 - c * eye(3)) / (1 - c);
    [~, j] = max(diag(S));
    axis = S(:, j) / sqrt(S(j, j));
    if axis' * skew < 0
        axis = -axis;
    end
end
end
