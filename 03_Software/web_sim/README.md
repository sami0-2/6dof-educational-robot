# EduArm web simulator

An interactive 3D simulator of the arm that runs in the browser. It shows the CAD meshes and uses
the same model as `matlab_sim/robot_dh.m` and the ROS 2 URDF. It has two halves:

- **Kinematics**: joint sliders, the IK gizmo, the 8 arm configurations, trajectories, singularities.
- **Tasks**: the pick-and-place, painting and Tower of Hanoi tasks run in closed loop with the PID or the
  computed-torque controller. This is a JavaScript port of the MATLAB model (`arm_control.slx`):
  the same planner, controller, stepper drives, gripper and spray, and the same results.

Plain HTML + JavaScript modules with three.js; nothing to install or build.

**Live version: <https://sami0-2.github.io/6dof-educational-robot/>** (GitHub Pages).

![Tasks panel: painting, PID vs computed torque](../../05_Media/web_sim/web_tasks_paint.jpg)

## Run it

The quickest way is the live version, <https://sami0-2.github.io/6dof-educational-robot/>. GitHub Pages publishes it from `main` with
`.github/workflows/pages.yml`: the workflow copies `web_sim/` and the URDF and meshes of
`eduarm_description` (the only Git LFS files it pulls) into a site with the same folder layout, so the
page's relative paths work unchanged. It runs on every push that changes those folders.

To run it from the repository:

The page loads the URDF and the STL meshes from `../ros2_ws/src/eduarm_description/`, so serve the
`03_Software` folder over http. Opening `index.html` directly (`file://`) does not work, because
browsers block those loads.

```powershell
cd 03_Software
python -m http.server 8765 --bind 127.0.0.1
```

Then open <http://localhost:8765/web_sim/> in the browser. three.js is loaded from the jsDelivr CDN,
so the first load needs internet access. The meshes are Git LFS files: if they fail to load, run
`git lfs pull`.

`check.html` (<http://localhost:8765/web_sim/check.html>) is the self-test. It must print **PASS**
(it takes about 20 s, because it runs all four task simulations).

## What you can do

| Panel | What it shows |
|---|---|
| Tasks | Choose pick-and-place, painting or the Tower of Hanoi (3 blocks, 7 moves, about 15 s to simulate), PID + gravity or computed torque (CTC), the bandwidth, and optionally a model error (the controller's belief of the link masses, an unknown payload). *Simulate* runs the closed loop in the background (pick-and-place about 1 s, painting about 5-10 s). The table keeps the last 3 runs per task, next to the MATLAB result of the same case where there is one. Click a run to play it: the arm, gripper, cube and paint move as simulated; the planned (dashed) and real tool paths are drawn. The chart is the tool position error over time on a log scale, with the gripper-closed or spraying phases shaded; hover it to read values, click it to jump there. |
| Joints | One slider per joint, inside the limits `cfg.qlim`, so you see forward kinematics directly. Hovering a row highlights the link that joint moves. The bar under each slider is the joint speed as a share of `cfg.qdMaxRef`; it turns red above 100 %. Presets: the Home / Ready / Left / Right poses of `demo_trajectory.py`. |
| Tool pose | `T = fkine(q)` as a 4x4 matrix, plus x y z and roll/pitch/yaw (`R = Rz(yaw) Ry(pitch) Rx(roll)`). Type a pose and press *Move*, or drag the amber gizmo in the view. While you drag, the inverse kinematics (IK) is solved every frame. *Point tool down* keeps the position and turns the tool to point straight down. |
| Arm configurations | All 8 closed-form IK solutions for the current tool pose: shoulder front/back × elbow ± × wrist ±. Grey rows break a joint limit. Click a row to move there: the tool stays in place while the arm changes shape. |
| Trajectory | Waypoints (current pose, or the ROS 2 demo route), played as joint-space quintic moves or as straight tool lines. Shows the tool path and the time each segment takes. |
| View | DH frames {0}…{6} with labels, the CAD meshes on/off, and the wrist-centre workspace as a point cloud coloured by how far it is from a singularity. |
| DH parameters | The DH table with the live θ = q + offset of each joint. |

The top-left badges show the manipulability `|det J|` (as % of its largest possible value), warnings
near the wrist, elbow and shoulder singularities, and a warning when part of the arm goes below the floor.

## How it works (for the thesis)

- **Forward kinematics**: `T = A1·A2·…·A6`, standard DH, `A_i = Rz(θ_i) Tz(d_i) Tx(a_i) Rx(α_i)`
  (`kinematics.js` `fkineAll`).
- **Inverse kinematics, closed form**: J4, J5 and J6 meet at one point (a spherical wrist), so the
  problem splits in two (Pieper's method):
  1. Wrist centre `pc = p − d6·z6` depends only on q1..q3. `q1 = atan2(yc, xc)` (or +180°). In the
     arm's plane, the upper arm (a2) and the forearm (d4) form a triangle, solved with the law of
     cosines: `cos q3 = (r² + s² − a2² − d4²) / (2·a2·d4)`, `q2 = atan2(r, s) − atan2(d4·sin q3, a2 + d4·cos q3)`.
  2. Wrist orientation `R36 = R03ᵀ·R = Rz(q4)·Ry(−q5)·Rz(q6)`, a ZYZ Euler decomposition.

  That gives 2 × 2 × 2 = 8 solutions. Each joint angle is then moved by ±360° to be as near the current
  angle as possible inside its limit. MATLAB uses the numerical `ik_robust.m` instead. Both give the
  same poses, and `check.html` tests the closed form.
- **Jacobian and singularities**: the geometric Jacobian `J` (like RTB `jacob0`). For this arm
  `|det J| = a2·d4·|sin q3|·r·|sin q5|`, with `r` the wrist centre's distance from the J1 axis.
  Each factor is one singularity: elbow straight, wrist centre on the J1 axis, J4 and J6 in line.
- **Straight-line moves**: the tool position is interpolated along a line and the orientation by
  slerp. IK runs at each of up to 600 steps, each step seeded with the one before. The timing caps the
  path speed at every step so that no joint exceeds `qdMaxRef` and the tool stays under 0.5 m/s, with
  limited acceleration. Near a singularity the joints need large angles for a small tool motion, so
  the arm slows down there. The message says how far the speed drops. A line that would make a joint
  jump (it passes through a singularity) is refused.
- **Joint moves**: every joint follows a quintic from rest to rest. The duration is set so the
  fastest joint just reaches its `qdMaxRef` (the quintic's peak speed is 15/8 × the average).

## The tasks, step by step

The Tasks panel runs the same chain as `simulate_controller.m`, in `js/sim.js`:

1. **Plan** (`planner.js`, port of `plan_task.m`): the task is a list of steps on tool poses
   `[x y z yaw]` with the tool pointing down: joint moves, straight lines, waits. IK every 10 ms
   (Newton, seeded with the previous solution), then a clamped cubic spline through those points
   gives `q`, `qd`, `qdd` every 1 ms. Also the gripper command (0 open … 1 closed) and the spray
   on/off signal.
2. **Measure** (`dynamics.js` `JointController`): every 1 ms the controller reads the joint angles
   through a 14-bit encoder on each motor shaft (so the angle is rounded to `2π / (2¹⁴·G)`). It
   estimates the speed by a backward difference smoothed by a 100 Hz low-pass filter.
3. **Decide** the motor torque, one of:
   - **PID + gravity**: `τ = Kp·e + Kd·ė + Ki·∫e + g(q)`. Each joint is its own loop; only
     gravity uses the model. The gains are tuned for the smallest inertia the joint ever sees,
     so where the arm is stretched out (more inertia) it is slower and lags behind.
   - **Computed torque (CTC)**: `τ = M(q)·(q̈d + Kd·ė + Kp·e + Ki·∫e) + C(q,q̇)·q̇ + g(q)`.
     The model cancels the arm's own inertia and coupling at every pose, so every joint follows the
     same error equation `ë + Kd·ė + Kp·e + Ki·∫e = 0`, with three poles at `−2π·bandwidth`.
   Both know the tool's mass and, while the gripper is closed, the mass of the object it holds. The torque is capped at
   the motor's limit, and it reaches the motor one sample (1 ms) later, as in the Simulink model.
4. **Drive**: the stepper can give at most its pull-out torque, which falls with speed
   (`pullOut`, port of `motor_torque_limit.m`). The gearbox multiplies it by `G·η`.
5. **Move** the arm: `(M(q) + Jr)·q̈ = τ_motor − C(q,q̇)·q̇ − g(q) − friction(q̇) + Jᵀ·F_tool`.
   `Jr = Jm·G²` is the rotor inertia seen through the gearbox; friction is Simscape's
   Stribeck/Coulomb/viscous curve. Integrated with 0.1 ms steps (10 per control period).
6. **Grip and paint**: the cube and the Hanoi blocks are free bodies. The table pushes them up with a
   stiff spring-damper, and a block resting on another pushes on it the same way (stacking); while
   the gripper is closed, a spring-damper pulls the held object to the grasp pose, and the opposite
   force acts on the tool (`tool_object_forces.m`). The airbrush lays a Gaussian spot of paint where the
   spray axis meets the canvas, every 5 ms (`spray.js`, port of `spray_deposit.m`).

The results are the numbers of `run_tasks.m` and `run_hanoi.m`: the largest tool position error, the
peak torque as a share of the motor's limit, where the cube ends up (place error, yaw error, slip in
the gripper), how even the paint is (coverage ≥ 90 % of the target, unevenness = std/mean, thinnest
point), and for Hanoi the worst block's distance from its place in the final tower, the worst slip,
and whether the tower is solved (every block within 5 mm).

**How close to MATLAB?** `check.html` compares everything. The inverse dynamics, gains, plan and
paint of the planned path agree to rounding. The closed-loop results agree within about 1.5 %
(for example pick-and-place, PID: max tool error 15.9 mm here, 16.1 mm in MATLAB; CTC: 0.101 mm
in both). The small difference is the integrator: Simscape uses a variable-step solver (ode23t),
the page a fixed 0.1 ms step. One number agrees less well: under PID, where each Hanoi block ends up
(the page gives 0.7 / 1.0 / 1.6 mm, MATLAB 0.9 / 0.3 / 0.5 mm). The PID lets go while the tool is still
settling 0.3-0.9 mm off target, and the block sticks to the table by friction somewhere in that band.
With computed torque the tool has settled when it lets go, and both give the same block positions.

The page does no collision checking between the arm's links.

## Files

```
index.html        the page (panel layout, import map for three.js)
css/style.css
js/kinematics.js  DH model, fkine, closed-form IK, Jacobian. Mirror of robot_dh.m, no three.js
js/urdf.js        reads eduarm.urdf, URDF forward kinematics
js/app.js         3D scene, meshes, gizmo, panels, trajectories
js/dynamics.js    inverse dynamics (RNE, port of rne_dh.m), M(q), drives, friction, the joint controller
js/planner.js     the three tasks and the planner (port of task_*.m and plan_task.m)
js/spray.js       paint deposit and statistics (port of spray_deposit.m)
js/sim.js         the closed loop (arm, drives, controller, cube, gripper), result numbers
js/sim_worker.js  runs planner + sim.js in a Web Worker so the page stays responsive
js/tasks_ui.js    Tasks panel, work cell (table, canvas, cube, blocks, gripper), playback, error chart
js/recorder.js    renders a task run to video frames (not loaded by the page, see below)
tools/            capture_server.py and frames_to_mp4.m for the videos (not published on Pages)
data/eduarm_params.json  every number of the dynamics and tasks, written by matlab_sim/export_web_params.m
check.html        self-test page (js/check.js); prints PASS
```

**Keep it in sync**: the meshes are placed by the URDF chain, while every number on the page comes
from the DH table in `kinematics.js`. If `robot_dh.m` changes (geometry or limits), update `DH`, `QLIM`
and `QD_MAX` in `kinematics.js`, regenerate the URDF (`export_urdf`, `verify_urdf`), and reopen
`check.html`: it fails until the two agree.

The dynamics and tasks take their numbers only from `data/eduarm_params.json` (link masses and
inertias, drives, controller settings, work cell, and MATLAB reference values for the checks). After
a change to `robot_dyn`, `actuator_params`, `control_params`, `workcell` or the task files, run
`export_web_params` in `matlab_sim/` (~3 min) and reopen `check.html`. After a new `run_tasks`, run
it too, so the table compares with the new MATLAB results.

In the browser console (F12), `eduarm.K` is the kinematics module and `eduarm.state.q` the current
joint angles. Example: `eduarm.K.fkine(eduarm.state.q)`, or `eduarm.setQ([0, 0.5, 1, 0, 0, 0])`.

## Recording videos

`05_Media/videos/web_*.mp4` are made from this page, frame by frame, so they play at an exact speed:

1. From `03_Software`, start the capture server instead of `http.server`. It serves the same files
   and also saves the frames the page sends it:
   `python web_sim/tools/capture_server.py C:\temp\frames` (port 8766).
2. Open <http://localhost:8766/web_sim/>, simulate the runs in the Tasks panel (PID, then CTC).
3. In the browser console (F12):
   ```js
   const R = await import('./js/recorder.js');
   await R.recordRun('web_pick_place_ctc', 'pick_place', 1, 1, 'Pick-and-place · computed-torque control (CTC), 4 Hz');
   await R.recordRun('web_paint_ctc', 'paint', 1, 2, 'Spray painting · computed-torque control (CTC), 4 Hz');
   await R.recordRun('web_paint_pid', 'paint', 0, 3, 'Spray painting · PID + gravity compensation, 4 Hz');
   ```
   Arguments: name, task, row of the run in the results table (0 = top), playback speed, caption.
   Each frame is 1280×720: the 3D view, a caption with time, tool error and phase, and the error chart.
4. In MATLAB, from `web_sim/tools`:
   `frames_to_mp4('C:\temp\frames', {'web_pick_place_ctc','web_paint_ctc','web_paint_pid'}, '..\..\..\05_Media\videos')`.

The screenshots in `05_Media/web_sim/` are plain screenshots of the page.
