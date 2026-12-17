function stl_shape(fileName, shape, dims)
% STL_SHAPE  Write a simple solid as an STL file for RoboDK.
%   stl_shape(fileName, shape, dims)
%   Inputs:
%     fileName  output STL path (char)
%     shape     'cylinder': dims = [radius height], axis along +z from z = 0
%               'box':      dims = [lx ly lz], centred in x and y, from z = 0
%               'tray':     dims = [lx ly lz wall floor], open box (outer
%                           size), centred in x and y, from z = 0
%               'cuboids':  dims = n x 6, one axis-aligned box per row
%                           [x0 y0 z0 x1 y1 z1] (two opposite corners)
%     dims      dimensions, mm (RoboDK reads STL files in mm)
switch shape
    case 'cylinder'
        n = 48;
        th = (0:n - 1)' * 2 * pi / n;
        r = dims(1);
        h = dims(2);
        V = [r * cos(th), r * sin(th), zeros(n, 1); r * cos(th), r * sin(th), h * ones(n, 1); 0 0 0; 0 0 h];
        F = zeros(4 * n, 3);
        for k = 1:n
            k2 = mod(k, n) + 1;
            F(4 * k - 3:4 * k, :) = [k, k2, n + k2; k, n + k2, n + k; 2 * n + 1, k2, k; 2 * n + 2, n + k, n + k2];
        end
    case 'box'
        [x, y, z] = deal(dims(1) / 2, dims(2) / 2, dims(3));
        [V, F] = cuboid([-x -y 0], [x y z]);
    case 'tray'
        [x, y, z, w, f] = deal(dims(1) / 2, dims(2) / 2, dims(3), dims(4), dims(5));
        lo = [-x -y 0; -x -y 0; x - w -y 0; -x -y 0; -x y - w 0];
        hi = [x y f; -x + w y z; x y z; x -y + w z; x y z];
        [V, F] = cuboids(lo, hi);
    case 'cuboids'
        [V, F] = cuboids(dims(:, 1:3), dims(:, 4:6));
    otherwise
        error('stl_shape:shape', 'Unknown shape "%s".', shape);
end
stlwrite(triangulation(F, V), fileName);
end

function [V, F] = cuboids(lo, hi)
% CUBOIDS  One mesh of the boxes from corners lo(i, :) to hi(i, :).
V = [];
F = [];
for i = 1:size(lo, 1)
    [Vi, Fi] = cuboid(lo(i, :), hi(i, :));
    F = [F; Fi + size(V, 1)]; %#ok<AGROW>
    V = [V; Vi]; %#ok<AGROW>
end
end

function [V, F] = cuboid(lo, hi)
% CUBOID  Vertices and outward triangles of an axis-aligned box from corner lo to corner hi.
V = [lo(1) lo(2) lo(3); hi(1) lo(2) lo(3); hi(1) hi(2) lo(3); lo(1) hi(2) lo(3);
    lo(1) lo(2) hi(3); hi(1) lo(2) hi(3); hi(1) hi(2) hi(3); lo(1) hi(2) hi(3)];
F = [1 3 2; 1 4 3; 5 6 7; 5 7 8; 1 2 6; 1 6 5; 2 3 7; 2 7 6; 3 4 8; 3 8 7; 4 1 5; 4 5 8];
end
