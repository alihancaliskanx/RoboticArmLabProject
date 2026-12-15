function rdk_check_path(paths)
% RDK_CHECK_PATH  Stop early if a file path cannot be passed to RoboDK.
%   rdk_check_path(paths)
%   Input:
%     paths  cell array of file paths (char)
%   The RoboDK API for MATLAB sends text as single bytes, so characters such
%   as ü, ş, ı or ğ (e.g. a "Masaüstü" or "Çağlar" folder) reach RoboDK
%   corrupted and loading or saving fails with an unclear error.
for i = 1:numel(paths)
    if any(double(paths{i}) > 127)
        error('rdk_check_path:nonAscii', ...
            'Path "%s" contains non-ASCII characters, which the RoboDK API cannot pass. Move the project to a folder with an ASCII-only path.', paths{i});
    end
end
end
