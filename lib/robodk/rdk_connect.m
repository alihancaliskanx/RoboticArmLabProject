function RDK = rdk_connect()
% RDK_CONNECT  Connect to a running RoboDK instance.
%   RDK = rdk_connect()
%   Output:
%     RDK  Robolink object (RoboDK API for MATLAB)
%   RoboDK must already be running: outside Windows, Robolink cannot start it
%   and reports a misleading "C:\RoboDK\bin\RoboDK.exe" path error instead.
try
    RDK = Robolink;
catch err
    error('rdk_connect:notRunning', ...
        'Could not connect to RoboDK on port 20500. Start RoboDK and run again. (%s)', err.message);
end
end
