%PRESENTATION_DEMO  The MATLAB part of the thesis demo, one section per step.
%
%   demo.cmd (repository root) opens this file in the editor. Run ONE
%   section at a time: click inside it and press Ctrl+Enter (Run Section).
%     1 model check (verify_dh)     2 four waypoints (test)
%     3 circle around the base      4 controller and task results (plots)
%     5 URDF check (verify_urdf)    6 backup videos
%   Sections 2 and 3 need about 2 minutes to simulate before Mechanics
%   Explorer plays the motion. Tip: run them once before the talk, then just
%   press Play in Mechanics Explorer to replay instantly. The long controller
%   and task simulations (10-40 min) are not run live: section 4 shows their
%   saved results.
%
%   See also VERIFY_DH, TEST, CIRCLE_DOWN, VERIFY_URDF, RECORD_VIDEOS.

clear; clc;

%% 1. The DH model matches the CAD / Simscape model (prints PASS)
verify_dh

%% 2. Inverse kinematics through four waypoints (Mechanics Explorer)
test

%% 3. Tool pointing straight down while the base turns a full circle
circle_down

%% 4. Results: PID vs computed torque, robustness, and the three tasks
media = fullfile('..', '..', '05_Media');
plots = {'controller/tool_error_waypoints.png', 'controller/joint_error_fast.png', ...
         'controller/robustness_summary.png', 'tasks/pick_place.png', 'tasks/paint_thickness.png', ...
         'tasks/hanoi.png'};
for k = 1:numel(plots)
    figure('Name', plots{k}, 'NumberTitle', 'off', 'Color', 'w');
    image(imread(fullfile(media, plots{k})));
    axis image off;
end
disp(readtable(fullfile(media, 'controller', 'controller_comparison.csv')));
disp(readtable(fullfile(media, 'tasks', 'task_results.csv')));
disp(readtable(fullfile(media, 'tasks', 'hanoi_results.csv')));

%% 5. The ROS 2 URDF matches the MATLAB model (prints PASS)
verify_urdf

%% 6. Backup videos (open the folder; double-click a video)
winopen(fullfile('..', '..', '05_Media', 'videos'));
