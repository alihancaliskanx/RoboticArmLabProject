function make_motor_parts(stepFile)
% MAKE_MOTOR_PARTS  Housing and end cap meshes of the cell motor from the RS-755 DC motor model.
%   make_motor_parts(stepFile)
%   Input:
%     stepFile  STEP file of the RS-755 DC motor (char), assets/parts/RS755-21B.STEP
%               in the repository. Model frame, mm: motor
%               axis along +y, rear face of the end cap at y = 0, seam between
%               end cap and housing at y = 24.6, front face at y = 59.6.
%   Writes assets/parts/motor_housing.stl and assets/parts/motor_cap.stl in mm,
%   scaled by 2 so that the motor suits the grippers of the cell. RoboDK meshes
%   the STEP file in a temporary station, so RoboDK must be running; the import
%   accuracy is set to 5 deg and 0.05 mm first, because the default turned the
%   housing into a 17-sided prism. Triangles are split at the seam by their
%   centroid; the inner wall of the housing reaches 3.6 mm past the seam and
%   is cut back to it. Part frames:
%     housing  origin on the axis at the front face, +z towards the open end
%     cap      origin on the axis at the rear face, +z towards the housing
%   The model is turned about its axis so that two opposite screw holes of the
%   end cap lie on the x axis of the cap (screw circle radius 34 mm).
scale = 2;
yFront = 59.6;
ySeam = 24.6;
hole = [14.42 9];
root = fileparts(fileparts(mfilename('fullpath')));
outDir = fullfile(root, 'assets', 'parts');
rdk_check_path({stepFile});
[~, ~] = mkdir(outDir);

RDK = rdk_connect();
RDK.Command('ImportAccuracyDeg', '5');
RDK.Command('ImportAccuracyMM', '0.05');
home = RDK.ActiveStation();
RDK.AddStation('motor_parts');
meshFile = [tempname '.stl'];
cleanup = onCleanup(@() delete(meshFile));
RDK.AddFile(stepFile).Save(meshFile);
rdk_close_stations(RDK, 'motor_parts');
RDK.setActiveStation(home);

mesh = stlread(meshFile);
P = mesh.Points;
F = mesh.ConnectivityList;
phi = pi / 2 - atan2(hole(2), hole(1));
xz = P(:, [1 3]) * [cos(phi) sin(phi); -sin(phi) cos(phi)];
P = [xz(:, 1), P(:, 2), xz(:, 2)];
inCap = mean(reshape(P(F, 2), size(F)), 2) < ySeam;
write_part(fullfile(outDir, 'motor_housing.stl'), F(~inCap, :), scale * [P(:, 1), P(:, 3), yFront - max(P(:, 2), ySeam)]);
write_part(fullfile(outDir, 'motor_cap.stl'), F(inCap, :), scale * [P(:, 3), P(:, 1), P(:, 2)]);
end

function write_part(file, F, V)
% WRITE_PART  Binary STL of the triangles F (rows of vertex indices into V, mm).
[used, ~, idx] = unique(F(:));
stlwrite(triangulation(reshape(idx, size(F)), V(used, :)), file);
end
