function ref = task_hanoi(n)
%TASK_HANOI  Tower of Hanoi: move a stack of blocks from spot A to spot C.
%
%   ref = task_hanoi()     the three blocks of workcell (W.hanoi)
%   ref = task_hanoi(n)    only the n largest blocks (n = 1..3; 2^n - 1
%                          moves), handy for a short test run
%
%   THE PUZZLE: the blocks start stacked on spot A, largest at the bottom.
%   Move the whole stack to spot C, one block at a time, never putting a
%   block on a smaller one; spot B is the spare. The recursive solution
%   needs 2^n - 1 moves (7 for three blocks):
%       to move the top m blocks from X to Z (via Y):
%         move the top m-1 blocks from X to Y (via Z),
%         move the m-th block from X to Z,
%         move the m-1 blocks from Y to Z (via X).
%   hanoi_moves() below writes out that list; the task layer then keeps
%   track of each stack, so every move knows how high it picks and places.
%
%   ONE MOVE (tool pointing down, yaw 0; heights from the stacks):
%     1. across to above the source stack, at the travel height
%     2. straight down to the top block (grasped 10 mm above its centre)
%     3. close the fingers                                  0.5 s wait
%     4. straight up to the travel height
%     5. straight across to above the target stack
%     6. straight down until the block sits on the stack (or the table)
%     7. open the fingers                                   0.5 s wait
%     8. straight up to the travel height
%   The travel height keeps the fingertips W.hanoi.clearance above a full
%   tower, so the straight lines never cross a stack. Line durations grow
%   with their length (0.6 s + 2 s/m vertical, 0.8 s + 2 s/m across).
%
%   ref : plan_task output (held = which block the fingers are on) plus
%     ref.objects  the blocks and their start poses (for simulate_controller)
%     ref.hanoi    moves (M x 3: block, from, to), pegs, goal (n x 3 final
%                  block centres), stacks after every move (cell)
%
%   See also PLAN_TASK, WORKCELL, TASK_PICK_PLACE, RUN_TASKS.

W = workcell();
H = W.hanoi;
if nargin < 1, n = H.n; end
assert(n >= 1 && n <= H.n, 'task_hanoi:n', 'n must be 1..%d.', H.n);
h = H.height;
peg = H.pegXY;
tipDepth = W.tool.palm(3) + W.tool.finger(3) - W.tool.tcp;      % fingertips below the TCP
zTravel = W.tableZ + H.n*h + H.clearance + tipDepth;              % TCP travel height
zCentre = @(level) W.tableZ + (level - 0.5)*h;                   % block centre, level 1 = on the table
ready = [W.readyTcp 0];

%% 1. Solve the puzzle and follow the stacks
moves = hanoi_moves(n, H.from, H.to, 6 - H.from - H.to);
stack = {[], [], []};                   % block numbers bottom -> top on each spot
stack{H.from} = 1:n;
M = size(moves, 1);
mv = zeros(M, 3);  history = cell(M, 1);
for m = 1:M
    a = moves(m, 1);  b = moves(m, 2);
    k = stack{a}(end);
    if ~isempty(stack{b}) && stack{b}(end) > k      % block 1 is the largest
        error('task_hanoi:rule', 'Move %d would put block %d on the smaller block %d.', ...
              m, k, stack{b}(end));
    end
    mv(m,:) = [k a b];
    stack{a}(end) = [];
    stack{b}(end+1) = k;
    history{m} = stack;
end

%% 2. Tool moves
S = @(type, pose, dur, grip, obj) struct('type', type, 'pose', pose, 'dur', dur, ...
        'profile', 'minjerk', 'speed', 0, 'grip', grip, 'spray', 0, 'obj', obj);
vert = @(dz) 0.6 + 2*abs(dz);
across = @(L) 0.8 + 2*L;
count = zeros(1, 3);  count(H.from) = n;   % blocks on each spot
steps = S('joint', [peg(H.from,:) zTravel 0], 2.0, 0, mv(1,1));
here = peg(H.from,:);
for m = 1:M
    k = mv(m,1);  a = mv(m,2);  b = mv(m,3);
    zPick  = zCentre(count(a)) + H.graspOff;        % TCP on the top block of a
    zPlace = zCentre(count(b) + 1) + H.graspOff;    % TCP with the block on top of b
    if norm(here - peg(a,:)) > 1e-9
        steps(end+1) = S('line', [peg(a,:) zTravel 0], across(norm(here - peg(a,:))), 0, k); %#ok<AGROW>
    end
    steps(end+1) = S('line', [peg(a,:) zPick 0],    vert(zTravel - zPick), 0, k);  %#ok<AGROW>
    steps(end+1) = S('wait', [],                     0.5, 1, k);                     %#ok<AGROW>
    steps(end+1) = S('line', [peg(a,:) zTravel 0],  vert(zTravel - zPick), 1, k);  %#ok<AGROW>
    steps(end+1) = S('line', [peg(b,:) zTravel 0],  across(norm(peg(b,:) - peg(a,:))), 1, k); %#ok<AGROW>
    steps(end+1) = S('line', [peg(b,:) zPlace 0],   vert(zTravel - zPlace), 1, k); %#ok<AGROW>
    steps(end+1) = S('wait', [],                     0.5, 0, k);                     %#ok<AGROW>
    steps(end+1) = S('line', [peg(b,:) zTravel 0],  vert(zTravel - zPlace), 0, k); %#ok<AGROW>
    count(a) = count(a) - 1;  count(b) = count(b) + 1;
    here = peg(b,:);
end
steps(end+1) = S('joint', ready, 2.0, 0, mv(end,1));
ref = plan_task(steps, ready, 'hanoi');

%% 3. The blocks (largest n of W.hanoi) and the expected result
blk = 1:n;
ref.objects.dims = [H.width(blk)' H.width(blk)' h*ones(n,1)];
ref.objects.mass = H.mass(blk)';
ref.objects.color = H.color(blk,:);
ref.objects.graspOff = H.graspOff * ones(n,1);
ref.objects.p0 = [repmat(peg(H.from,:), n, 1) zCentre(1:n)'];     % stacked on A, touching
ref.objects.yaw0 = zeros(n,1);
ref.hanoi.moves = mv;
ref.hanoi.pegs = peg;
ref.hanoi.goal = [repmat(peg(H.to,:), n, 1) zCentre(1:n)'];
ref.hanoi.stacks = history;
fprintf('hanoi: %d blocks, %d moves:', n, M);
fprintf(' %d:%c%c', [mv(:,1)'; 'A' + mv(:,2)' - 1; 'A' + mv(:,3)' - 1]);
fprintf('\n');
end

%% -----------------------------------------------------------------------
function mv = hanoi_moves(m, from, to, via)
% Moves [from to] that carry the top m blocks from spot 'from' to spot 'to'.
if m == 0
    mv = zeros(0, 2);
    return
end
mv = [hanoi_moves(m-1, from, via, to)
      from to
      hanoi_moves(m-1, via, to, from)];
end
