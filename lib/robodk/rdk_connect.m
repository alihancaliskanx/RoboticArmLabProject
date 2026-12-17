function RDK = rdk_connect()
% RDK_CONNECT  Connect to a running RoboDK instance.
%   RDK = rdk_connect()
%   Output:
%     RDK  Robolink object (RoboDK API for MATLAB)
%   RoboDK must already be running: outside Windows, Robolink cannot start it
%   and reports a misleading "C:\RoboDK\bin\RoboDK.exe" path error instead.
%   RoboDK sometimes drops a new connection (broken pipe) when another API
%   client disconnected a moment before, so the connection is tried three
%   times, 1 s apart.
for attempt = 1:3
    try
        RDK = Robolink;
        return
    catch err
        pause(1);
    end
end
error('rdk_connect:notRunning', ...
    'Could not connect to RoboDK on port 20500. Start RoboDK and run again. (%s)', err.message);
end
