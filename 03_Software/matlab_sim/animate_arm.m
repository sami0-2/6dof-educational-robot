function animate_arm(file, t, q, opts)
%ANIMATE_ARM  Render an MP4 video of the arm (CAD meshes) moving through q(t).
%
%   animate_arm(file, t, q)
%   animate_arm(file, t, q, opts)
%
%   file : output .mp4
%   t    : Nx1 time, s;  q : Nx6 DH joint angles, rad (robot_dh convention)
%   opts : struct, every field optional
%     title  text at the top                       subtitle  second line
%     cell   true: draw the work cell (workcell): table, canvas, gripper
%            on the flange, and the cube if cubeP is given
%     grip   Nx1 gripper command 0..1 (fingers open .. closed on the cube)
%     held   Nx1 object in the fingers (sets how far they close; objP only)
%     cubeP, cubeR  Nx3 / 3x3xN cube pose, DH base frame (simulate_controller)
%     objP, objR    Nx3xM / 3x3xNxM poses of M objects (simulate_controller),
%                   drawn instead of the cube, with
%     objects       their sizes and colours (ref.objects: dims, color)
%     pegs          Kx2 spots to mark on the table (Tower of Hanoi), labelled A, B, ...
%     spray  Nx1 airbrush on/off: the nozzle's track is painted on the canvas
%     err    Nx1 tool position error, m (shown as text)
%     view   [azimuth elevation], deg (default [38 20])
%     fps    frames per second (default 30)
%
%   Each CAD part is the STL mesh of the ROS package (metres, part frame),
%   placed with the same Simscape joint chain as the simulations
%   (sm_part_poses), so the picture is the simulated arm. Runs in -batch.
%
%   See also RECORD_VIDEOS, SM_PART_POSES, WORKCELL.

%% 1. Options and data
if nargin < 4, opts = struct(); end
o = @(name, default) getfield_default(opts, name, default);
fps = o('fps', 30);
useCell = o('cell', false);
[robot, cfg] = robot_dh();
W = workcell();
smiData = load_smidata();
here = fileparts(mfilename('fullpath'));
meshDir = fullfile(here, '..', 'ros2_ws', 'src', 'eduarm_description', 'meshes');
parts = {'base', 'base_joint', 'shoulder', 'elbow', 'wrist_roll', 'wrist_yaw', 'wrist_pitch'};

tv = (t(1):1/fps:t(end))';
tv = [tv; repmat(tv(end), fps, 1)];                 % hold the last pose for 1 s
idx = interp1(t, (1:numel(t))', tv, 'nearest');
qv = interp1(t, q, tv);

%% 2. Figure and scene
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1280 720]);
ax = axes(fig, 'Position', [0 0 1 0.88]);
hold(ax, 'on'); axis(ax, 'equal', 'off');
xlim(ax, [-0.7 1.4]); ylim(ax, [-1.1 1.1]); zlim(ax, [0 1.55]);
view(ax, o('view', [38 20]));
camproj(ax, 'perspective');
camtarget(ax, [0.3 0 0.55]); camva(ax, 6);           % frame the arm's workspace
grey = [0.62 0.67 0.78];
floor_grid(ax);
for k = 1:7
    TR = stlread(fullfile(meshDir, parts{k} + ".stl"));
    pm(k).P = TR.Points; %#ok<AGROW>
    pm(k).h = patch(ax, 'Faces', TR.ConnectivityList, 'Vertices', TR.Points, ...
        'FaceColor', grey, 'EdgeColor', 'none', 'FaceLighting', 'flat', ...
        'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.25); %#ok<AGROW>
end
if useCell
    draw_box(ax, transl(0.6, 0, W.tableZ - 0.01), [0.6 1.2 0.02], [0.78 0.62 0.45]);         % table
    draw_box(ax, transl([W.canvas.center W.canvas.z - 0.001]), [W.canvas.size 0.002], [0.96 0.96 0.93]);
    hPalm = draw_box(ax, eye(4), W.tool.palm, [0.35 0.37 0.42]);
    hF(1) = draw_box(ax, eye(4), W.tool.finger, [0.35 0.37 0.42]);
    hF(2) = draw_box(ax, eye(4), W.tool.finger, [0.35 0.37 0.42]);
    objP = o('objP', []);  objR = o('objR', []);
    if isempty(objP) && ~isempty(o('cubeP', []))     % the cube = one object
        objP = opts.cubeP;  objR = reshape(opts.cubeR, 3, 3, [], 1);
        ob = struct('dims', W.obj.size*[1 1 1], 'color', [0.85 0.2 0.15]);
    else
        ob = o('objects', struct('dims', zeros(0, 3), 'color', zeros(0, 3)));
    end
    hObj = gobjects(1, size(objP, 3));
    for k = 1:size(objP, 3)
        hObj(k) = draw_box(ax, eye(4), ob.dims(k,:), ob.color(k,:));
    end
    pegs = o('pegs', zeros(0, 2));
    for k = 1:size(pegs, 1)                          % spot outline + letter
        sq = 0.05 * [-1 -1; 1 -1; 1 1; -1 1; -1 -1];
        plot3(ax, pegs(k,1) + sq(:,1), pegs(k,2) + sq(:,2), (W.tableZ + 5e-4)*ones(5,1), ...
              'Color', [0.35 0.3 0.25], 'LineWidth', 1.5);
        text(ax, pegs(k,1) + 0.085, pegs(k,2), W.tableZ + 0.003, char('A' + k - 1), ...   % front edge
             'FontSize', 14, 'FontWeight', 'bold', 'Color', [0.3 0.25 0.2], ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');  % above the table top
    end
    hPaint = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.1 0.35 0.85], 'LineWidth', 9);
end
light(ax, 'Position', [1 -1 2], 'Style', 'infinite');
light(ax, 'Position', [-1 1 1.5], 'Style', 'infinite', 'Color', 0.5*[1 1 1]);
annotation(fig, 'textbox', [0 0.9 1 0.1], 'String', o('title', ''), 'EdgeColor', 'none', ...
    'HorizontalAlignment', 'center', 'FontSize', 20, 'FontWeight', 'bold');
annotation(fig, 'textbox', [0 0.86 1 0.05], 'String', o('subtitle', ''), 'EdgeColor', 'none', ...
    'HorizontalAlignment', 'center', 'FontSize', 13, 'Color', [0.3 0.3 0.3]);
hTime = annotation(fig, 'textbox', [0.02 0.02 0.5 0.06], 'String', '', 'EdgeColor', 'none', ...
    'FontSize', 14, 'Color', [0.2 0.2 0.2]);

%% 3. Frames
vw = VideoWriter(file, 'MPEG-4');
vw.FrameRate = fps; vw.Quality = 95;
open(vw);
closer = onCleanup(@() close(vw));
spray = o('spray', []); grip = o('grip', []); err = o('err', []);
paint = zeros(0, 3);
for f = 1:numel(tv)
    Tw = sm_part_poses(smiData, cfg.toSim(qv(f,:)));
    for k = 1:7
        T = cfg.T_world_base \ Tw(:,:,k);
        set(pm(k).h, 'Vertices', pm(k).P * T(1:3,1:3)' + T(1:3,4)');
    end
    i = idx(f);
    if useCell
        T6 = robot.fkine(qv(f,:)).T;
        set_box(hPalm, T6 * transl(0, 0, W.tool.palm(3)/2), W.tool.palm);
        g = 0; if ~isempty(grip), g = grip(i); end
        closedHalf = W.tool.closedHalf;
        held = o('held', []);
        if ~isempty(held) && held(i) >= 1 && held(i) <= size(ob.dims, 1)
            closedHalf = ob.dims(held(i), 1) / 2;    % fingers close on that object
        end
        fp = W.tool.openHalf - g * (W.tool.openHalf - closedHalf);
        zf = W.tool.palm(3) + W.tool.finger(3)/2;
        set_box(hF(1), T6 * transl( fp + W.tool.finger(1)/2, 0, zf), W.tool.finger);
        set_box(hF(2), T6 * transl(-fp - W.tool.finger(1)/2, 0, zf), W.tool.finger);
        for k = 1:numel(hObj)
            set_box(hObj(k), [objR(:,:,i,k) objP(i,:,k)'; 0 0 0 1], ob.dims(k,:));
        end
        if ~isempty(spray)
            nz = T6 * [0; 0; W.tool.nozzle; 1];
            if spray(i) > 0.5
                paint(end+1, :) = [nz(1) nz(2) W.canvas.z + 0.002]; %#ok<AGROW>
            elseif ~isempty(paint) && ~isnan(paint(end, 1))
                paint(end+1, :) = NaN; %#ok<AGROW>
            end
            set(hPaint, 'XData', paint(:,1), 'YData', paint(:,2), 'ZData', paint(:,3));
        end
    end
    s = sprintf('t = %5.1f s', tv(f) - t(1));
    if ~isempty(err), s = sprintf('%s     tool position error %6.2f mm', s, 1000*err(i)); end
    hTime.String = s;
    writeVideo(vw, getframe(fig));
end
clear closer
close(fig);
fprintf('animate_arm: wrote %s (%d frames, %.1f s)\n', file, numel(tv), numel(tv)/fps);
end

function v = getfield_default(s, name, default)
if isfield(s, name), v = s.(name); else, v = default; end
end

function T = transl(x, y, z)
% 4x4 translation (row vector or three scalars); avoids RTB's version here.
if nargin == 1, p = x(:); else, p = [x; y; z]; end
T = [eye(3) p; 0 0 0 1];
end

function h = draw_box(ax, T, dims, color)
% A box of size dims centred at pose T, as a patch.
h = patch(ax, 'Faces', [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], ...
    'Vertices', zeros(8, 3), 'FaceColor', color, 'EdgeColor', 0.4*color, ...
    'FaceLighting', 'flat', 'AmbientStrength', 0.5);
set_box(h, T, dims);
end

function set_box(h, T, dims)
c = 0.5 * [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] .* dims(:)';
set(h, 'Vertices', c * T(1:3,1:3)' + T(1:3,4)');
end

function floor_grid(ax)
% Light floor with a 0.25 m grid.
patch(ax, 'XData', [-0.7 1.4 1.4 -0.7], 'YData', [-1.1 -1.1 1.1 1.1], 'ZData', zeros(1, 4), ...
    'FaceColor', [0.93 0.94 0.95], 'EdgeColor', 'none', 'FaceLighting', 'none');
for x = -0.5:0.25:1.25
    plot3(ax, [x x], [-1.1 1.1], [0.001 0.001], 'Color', [0.82 0.83 0.86]);
end
for y = -1:0.25:1
    plot3(ax, [-0.7 1.4], [y y], [0.001 0.001], 'Color', [0.82 0.83 0.86]);
end
end

function smiData = load_smidata() %#ok<STOUT> set by the data script
Assem1_DataFile;
end
