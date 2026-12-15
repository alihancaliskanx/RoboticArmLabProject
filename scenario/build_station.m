function station = build_station(RDK, cfg)
% BUILD_STATION  Build the project station in RoboDK and save it as istasyon.rdk.
%   station = build_station(RDK, cfg)
%   Inputs:
%     RDK  Robolink object
%     cfg  struct from project_config
%   Output (struct):
%     station.robot  painter robot (RobolinkItem)
%     station.tool   paint gun (RobolinkItem)
%   Any open station with the same name is closed first.
rdk_check_path({cfg.paths.station, cfg.paths.robotFile, cfg.paths.paintGun});
rdk_close_stations(RDK, cfg.station.name);
RDK.AddStation(cfg.station.name);

robot = RDK.AddFile(cfg.paths.robotFile);
robot.setName(cfg.robots.painter.name);
robot.Parent().setName([cfg.robots.painter.name ' Base']);
tool = RDK.AddFile(cfg.paths.paintGun, robot);
tool.setName(cfg.robots.painter.toolName);
robot.setPoseTool(tool);
robot.setPoseFrame(robot.Parent());

RDK.Save(cfg.paths.station);
station.robot = robot;
station.tool = tool;
end
