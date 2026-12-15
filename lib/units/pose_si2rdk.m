function T_rdk = pose_si2rdk(T_si)
% POSE_SI2RDK  Convert an SI pose (m) to RoboDK units (mm).
%   T_rdk = pose_si2rdk(T_si)
%   Input:
%     T_si   4x4 homogeneous transform, translation in m
%   Output:
%     T_rdk  same transform, translation in mm (RoboDK convention)
T_rdk = T_si;
T_rdk(1:3, 4) = T_si(1:3, 4) * 1000;
end
