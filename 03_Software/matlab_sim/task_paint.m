function ref = task_paint()
%TASK_PAINT  Spray-paint the canvas one colour with back-and-forth strokes.
%
%   ref = task_paint()
%
%   Raster ("lawnmower") pattern, the standard spray-painting path:
%   - strokes run along y (across the arm's front), the nozzle W.spray.standoff
%     above the canvas, pointing straight down;
%   - each stroke: speed up off the canvas (airbrush off), cross the canvas
%     at constant speed W.spray.speed (airbrush on, from W.spray.overrun before
%     the edge to W.spray.overrun after it), slow down off the canvas (off);
%   - then step W.spray.spacing along x to the next stroke and go back the
%     other way. Strokes cover the canvas plus about 2 sigma beyond its x edges
%     so the edges get the full thickness too.
%   Constant speed while spraying is what makes the coat even: paint laid
%   down per unit length = flow / speed.
%
%   See also PLAN_TASK, WORKCELL, SPRAY_DEPOSIT, RUN_TASKS.

W = workcell();
c = W.canvas.center;  sz = W.canvas.size;  sp = W.spray;
% TCP height that puts the nozzle at the standoff (tool down: TCP is below the nozzle)
zT = W.canvas.z + sp.standoff - (W.tool.tcp - W.tool.nozzle);
zUp = zT + 0.10;                       % approach height
yaw = 0;

xEdge = c(1) + [-1 1]*sz(1)/2;
xs = xEdge(1) - 2*sp.sigma : sp.spacing : xEdge(2) + 2*sp.sigma + 1e-9;
yOn  = c(2) + sz(2)/2 + sp.overrun;    % airbrush on between -yOn and +yOn (relative)
yEnd = yOn + sp.ramp;                  % stroke ends (at rest) here
ready = [W.readyTcp 0];

S = @(type, pose, dur, profile, speed, spray) struct('type', type, 'pose', pose, ...
        'dur', dur, 'profile', profile, 'speed', speed, 'grip', 0, 'spray', spray);
dirn = -1;                             % first stroke goes from +y to -y
steps = [S('joint', [xs(1) -dirn*yEnd zUp yaw], 2.5, 'minjerk', 0, 0)
         S('line',  [xs(1) -dirn*yEnd zT  yaw], 1.0, 'minjerk', 0, 0)];
for i = 1:numel(xs)
    x = xs(i);
    % The stroke starts at rest at y = -dirn*yEnd (off the canvas).
    steps = [steps
             S('line', [x -dirn*yOn  zT yaw], 0, 'accel', sp.speed, 0)   % speed up, airbrush off
             S('line', [x  dirn*yOn  zT yaw], 0, 'const', sp.speed, 1)   % across the canvas, on
             S('line', [x  dirn*yEnd zT yaw], 0, 'decel', sp.speed, 0)]; %#ok<AGROW> slow down, off
    if i < numel(xs)                   % step over to the next stroke
        steps = [steps
                 S('line', [xs(i+1) dirn*yEnd zT yaw], 0.4, 'minjerk', 0, 0)]; %#ok<AGROW>
    end
    dirn = -dirn;
end
steps = [steps
         S('line',  [xs(end) -dirn*yEnd zUp yaw], 1.0, 'minjerk', 0, 0)
         S('joint', ready, 2.5, 'minjerk', 0, 0)];
ref = plan_task(steps, ready, 'paint');
end
