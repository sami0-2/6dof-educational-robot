function ref = task_pick_place()
%TASK_PICK_PLACE  Pick the cube at spot A, turn it 90 deg, place it at spot B.
%
%   ref = task_pick_place()
%
%   Sequence (tool pointing down; workcell gives the positions):
%     1. ready pose -> above the cube                 joint move, 2.0 s
%     2. straight down to the grasp pose              1.2 s
%     3. close the fingers                            0.5 s wait
%     4. straight up                                  1.2 s
%     5. straight across to above B, turning 90 deg   2.5 s
%     6. straight down until the cube sits on the table at B   1.2 s
%     7. open the fingers                             0.5 s wait
%     8. straight up                                  1.2 s
%     9. back to the ready pose                       joint move, 2.0 s
%
%   Straight vertical approach and retreat keep the fingers clear of the cube
%   and the cube level while it is carried.
%
%   See also PLAN_TASK, WORKCELL, TASK_PAINT, RUN_TASKS.

W = workcell();
zG = W.tableZ + W.obj.size/2;          % TCP height when grasping (cube centre)
zU = zG + W.obj.lift;                  % approach / retreat height
A = W.obj.pickXY;  B = W.obj.placeXY;
yA = W.obj.pickYaw;  yB = W.obj.placeYaw;
ready = [W.readyTcp 0];

S = @(type, pose, dur, grip) struct('type', type, 'pose', pose, 'dur', dur, ...
        'profile', 'minjerk', 'speed', 0, 'grip', grip, 'spray', 0);
steps = [S('joint', [A zU yA], 2.0, 0)
         S('line',  [A zG yA], 1.2, 0)
         S('wait',  [],        0.5, 1)
         S('line',  [A zU yA], 1.2, 1)
         S('line',  [B zU yB], 2.5, 1)
         S('line',  [B zG yB], 1.2, 1)
         S('wait',  [],        0.5, 0)
         S('line',  [B zU yB], 1.2, 0)
         S('joint', ready,     2.0, 0)];
ref = plan_task(steps, ready, 'pick_place');
end
