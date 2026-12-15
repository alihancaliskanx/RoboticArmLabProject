function T_si = pose_rdk2si(T_rdk)
% POSE_RDK2SI  Convert a RoboDK pose (mm) to SI units (m).
%   T_si = pose_rdk2si(T_rdk)
%   Input:
%     T_rdk  4x4 homogeneous transform, translation in mm (RoboDK convention)
%   Output:
%     T_si   same transform, translation in m
T_si = T_rdk;
T_si(1:3, 4) = T_rdk(1:3, 4) / 1000;
end
