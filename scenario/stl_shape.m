function stl_shape(fileName, shape, dims)
% STL_SHAPE  Write a simple solid as an STL file for RoboDK.
%   stl_shape(fileName, shape, dims)
%   Inputs:
%     fileName  output STL path (char)
%     shape     'cylinder': dims = [radius height], axis along +z from z = 0
%               'box':      dims = [lx ly lz], centred in x and y, from z = 0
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
        V = [-x -y 0; x -y 0; x y 0; -x y 0; -x -y z; x -y z; x y z; -x y z];
        F = [1 3 2; 1 4 3; 5 6 7; 5 7 8; 1 2 6; 1 6 5; 2 3 7; 2 7 6; 3 4 8; 3 8 7; 4 1 5; 4 5 8];
    otherwise
        error('stl_shape:shape', 'Unknown shape "%s".', shape);
end
stlwrite(triangulation(F, V), fileName);
end
