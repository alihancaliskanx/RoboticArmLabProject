function rdk_close_stations(RDK, name)
% RDK_CLOSE_STATIONS  Close every open RoboDK station with the given name.
%   rdk_close_stations(RDK, name)
%   Inputs:
%     RDK   Robolink object
%     name  station name (char), exact match
%   Stations are closed without saving. Leftover stations from earlier runs
%   otherwise make item lookups and camera snapshots hit the wrong station.
stations = RDK.getOpenStations();
for i = 1:numel(stations)
    if strcmp(stations{i}.Name(), name)
        RDK.setActiveStation(stations{i});
        RDK.CloseStation();
    end
end
end
