function record_videos(names, reuse)
%RECORD_VIDEOS  Record presentation videos of the simulated arm (MP4).
%
%   record_videos               records all four videos below
%   record_videos(names)        only some, e.g. record_videos({'waypoints', 'pick_place'})
%   record_videos(names, true)  re-render the task videos from the last
%                               simulation (kept in tempdir) instead of re-running it
%
%   Writes to 05_Media/videos/ (1280x720, 30 frames/s, real time):
%     simscape_waypoints.mp4    test.m: IK through four waypoints (8 s)
%     simscape_circle_down.mp4  circle_down.m: tool down, base turns 360 deg (17 s)
%     simscape_pick_place.mp4   pick-and-place with computed torque (12.8 s)
%     simscape_paint.mp4        spray painting with computed torque (66.5 s)
%   The first two replay the motion-driven Assem1 runs; the task videos show
%   the closed-loop arm_control run (controller, steppers, gripper, cube),
%   with the live tool position error. animate_arm draws the frames, so the
%   camera is fixed and z is up (Mechanics Explorer's view cannot be set from
%   code). Runs in -batch. The task runs are slow: simulating 1 s takes
%   about 12 s, so all four take about 25 min.
%
%   See also ANIMATE_ARM, TEST, CIRCLE_DOWN, SIMULATE_CONTROLLER, RUN_TASKS.

%% 1. What to record
vids = {'waypoints', 'circle_down', 'pick_place', 'paint'};
if nargin < 1 || isempty(names), names = vids; end
if nargin < 2, reuse = false; end
names = cellstr(names);
bad = setdiff(names, vids);
assert(isempty(bad), 'record_videos:name', 'Unknown video: %s', strjoin(bad, ', '));
outDir = fullfile(fileparts(mfilename('fullpath')), '..', '..', '05_Media', 'videos');
if ~exist(outDir, 'dir'), mkdir(outDir); end
file = @(name) char(fullfile(outDir, "simscape_" + name + ".mp4"));

%% 2. Kinematic demos (Assem1, joints follow q_traj exactly)
demo = struct( ...
    'waypoints',   {{'test', 'Four waypoints: inverse kinematics + joint trajectory'}}, ...
    'circle_down', {{'circle_down', 'Tool pointing down, base turns a full circle'}});
for name = reshape(intersect(names, fieldnames(demo), 'stable'), 1, [])  % row: for runs over columns
    d = demo.(name{1});
    fprintf('\n=== %s: running %s ...\n', name{1}, d{1});
    evalin('base', d{1});                  % the scripts expect the base workspace
    animate_arm(file(name{1}), evalin('base', 't'), evalin('base', 'q_all'), ...
        struct('title', d{2}, 'subtitle', 'Simscape Multibody, kinematic playback (Assem1)'));
end

%% 3. Tasks (arm_control: controller + stepper drives + gripper + cube)
if ismember('pick_place', names)
    [~, r] = task_run('pick_place', @task_pick_place, reuse);
    animate_arm(file('pick_place'), r.t, r.q, struct('cell', true, 'grip', r.grip, ...
        'cubeP', r.cubeP, 'cubeR', r.cubeR, 'err', r.eTool, 'view', [20 24], ...
        'title', 'Pick-and-place: move the cube from A to B, turned 90 deg', ...
        'subtitle', 'Closed loop: computed-torque control, stepper drives, 1 kHz (arm\_control)'));
end
if ismember('paint', names)
    [ref, r] = task_run('paint', @task_paint, reuse);
    spray = interp1(ref.t, ref.spray, r.t, 'previous', 0);
    animate_arm(file('paint'), r.t, r.q, struct('cell', true, 'grip', r.grip, ...
        'spray', spray, 'err', r.eTool, 'view', [28 30], ...
        'title', 'Spray painting the canvas (airbrush in the gripper palm)', ...
        'subtitle', 'Closed loop: computed-torque control, stepper drives, 1 kHz (arm\_control)'));
end
end

function [ref, r] = task_run(name, planner, reuse)
% Plan and simulate one task with computed torque. The result is kept in
% tempdir, so record_videos(names, true) can re-render without re-simulating.
cache = fullfile(tempdir, "eduarm_video_" + name + ".mat");
if reuse && isfile(cache)
    fprintf('\n=== %s: reusing the simulation in %s\n', name, cache);
    S = load(cache); ref = S.ref; r = S.r;
    return
end
fprintf('\n=== %s: simulating (about 12 s per simulated second) ...\n', name);
ref = planner();
r = simulate_controller('ctc', ref);
save(cache, 'ref', 'r');
end
