function ctx = open_station(cfg)
% OPEN_STATION  Open the project station in RoboDK and return the analysed robot.
%   ctx = open_station(cfg)
%   Input:
%     cfg  struct from project_config
%   Output (struct):
%     ctx.RDK         Robolink object
%     ctx.robot       painter robot (RobolinkItem), active tool = paint gun,
%                     reference frame = its base frame
%     ctx.T_tool      flange to TCP transform, 4x4, m (from robot.PoseTool)
%     ctx.jointSense  6x1 of +1/-1, q_MDH = jointSense .* q_RoboDK
%   Loads istasyon.rdk when it exists, otherwise builds and saves it. Stops
%   with an error if the paint gun TCP in RoboDK differs from
%   cfg.robots.painter.toolPose, which jacobian_analytic was derived with.
rdk_check_path({cfg.paths.station, cfg.paths.robotFile, cfg.paths.paintGun});
RDK = rdk_connect();
rdk_close_stations(RDK, cfg.station.name);
if isfile(cfg.paths.station)
    RDK.AddFile(cfg.paths.station);
else
    build_station(RDK, cfg);
end
robot = rdk_item(RDK, cfg.robots.painter.name, RDK.ITEM_TYPE_ROBOT);
robot.setPoseTool(rdk_item(RDK, cfg.robots.painter.toolName, RDK.ITEM_TYPE_TOOL));
robot.setPoseFrame(robot.Parent());

ctx.RDK = RDK;
ctx.robot = robot;
ctx.T_tool = pose_rdk2si(robot.PoseTool());
ctx.jointSense = cfg.c8.jointSense;

[dPos, dAng] = pose_error(ctx.T_tool, cfg.robots.painter.toolPose);
if dPos > 1e-9 || dAng > 1e-9
    error('open_station:toolPose', ...
        'Paint gun TCP in RoboDK differs from cfg.robots.painter.toolPose by %.3g m / %.3g rad.', dPos, dAng);
end
end
