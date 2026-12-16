function run_parallel(robots, queues, tick)
% RUN_PARALLEL  Run one command queue per robot at the same time.
%   run_parallel(robots, queues, tick)
%   Inputs:
%     robots  cell array of RoboDK robot items
%     queues  cell array of the same size; queues{r} is a cell array of
%             function handles. A handle either starts a non-blocking motion
%             of robots{r} (MoveJ / MoveL with blocking = 0) or performs an
%             instant action (attach a part, switch the spray, take a picture).
%     tick    function handle called on every polling cycle (conveyors), or []
%   The next handle of a queue runs as soon as its robot is no longer busy,
%   so the robots move in parallel and each queue keeps its own order. The
%   function returns when every queue is empty and every robot has stopped.
next = ones(1, numel(robots));
while true
    active = false;
    for r = 1:numel(robots)
        busy = robots{r}.Busy();
        if next(r) <= numel(queues{r})
            active = true;
            if ~busy
                queues{r}{next(r)}();
                next(r) = next(r) + 1;
            end
        elseif busy
            active = true;
        end
    end
    if ~isempty(tick)
        tick();
    end
    if ~active
        break
    end
end
end
