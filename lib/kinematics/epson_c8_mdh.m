function MDH = epson_c8_mdh()
% EPSON_C8_MDH  Modified DH (Craig) table of the Epson C8 (C8-A701).
%   MDH = epson_c8_mdh()
%   Output:
%     MDH  6 x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%          theta_offset_i (rad)], all joints revolute.
%   Link lengths from the Epson "Manipulator manual C8 series Rev.8" (outer
%   dimensions of C8-A701): J2 height 472 mm, J1-J2 offset 100 mm, upper arm
%   300 mm, J3-J4 offset 30 mm, forearm 310 mm, wrist centre to flange 80 mm.
%   Zero posture of this table: upper arm vertical, forearm horizontal along
%   +x, flange axis along +x. Frame 6 is the flange.
MDH = [ 0,      0,     0.472,  0;
       -pi / 2, 0.100, 0,     -pi / 2;
        0,      0.300, 0,      0;
       -pi / 2, 0.030, 0.310,  0;
        pi / 2, 0,     0,      0;
       -pi / 2, 0,     0.080,  0];
end
