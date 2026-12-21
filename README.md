# 6-DOF Educational Robot

**Design and Control of an Open-Architecture 6 Degree of Freedom Educational Manipulator**
Course project for **Introduction to Robotics**, Department of Electromechanical Engineering, AASTU (Addis Ababa).
The assignment: pick a real working robot, then model and recreate it in MATLAB (Peter Corke's Robotics
Toolbox) and ROS 2. We chose the NEURA Robotics MAiRA cobot. The interactive web simulator is an extra.

A full-size (about 1.2 m reach), six-joint, all-revolute serial arm. It is designed in SolidWorks,
simulated in MATLAB/Simscape Multibody (kinematics with Peter Corke's Robotics Toolbox), in ROS 2 Jazzy
(RViz, Gazebo) and in a browser. The joint drives are modelled as stepper motors with gearboxes and
magnetic encoders.

## Repository layout

```
01_Hardware/                SolidWorks CAD (source of truth for geometry)
  Assem1.SLDASM             Top-level assembly
  Base, Base_joint, Shoulder, Elbow, Wrist_roll, Wrist_yaw, Wrist_pitch .SLDPRT
02_Electronics/             (planned) motor, driver and encoder selection, wiring, power
03_Software/
  matlab_sim/               MATLAB / Simulink simulation
    Assem1.xml              Simscape Multibody Link export of Assem1.SLDASM
    *_Default_sldprt.STEP   Part geometry referenced by Assem1.xml
    Assem1_DataFile.m       smiData: frames, mass properties, joint home angles (patched, see below)
    Assem1.slx              Simscape model, joints driven by q_traj from the workspace
    robot_dh.m              DH model + mapping to the Simscape joint angles
    verify_dh.m             Checks robot_dh.m against the Simscape model (chain + simulation);
                            prints PASS or errors out
    ik_robust.m             Multi-start numerical IK (picks the solution nearest the seed)
    tr_rot.m                Radians-only rotation helper (use instead of trotx/troty/trotz)
    test.m                  IK through 4 waypoints -> jtraj -> Simscape animation
    run_kinematics.m        IK + Jacobian for one target pose -> Simscape
    circle_down.m           Tool points straight down just outside the base, base turns 360 deg
    sm_part_poses.m         World pose of every CAD part along the Simscape joint chain
    scale_smidata_mass.m    Scales the CAD masses to the 50 kg reference weight (NEURA MAiRA)
    -- dynamics and control (see 04_Docs/Controller_Design.md) --
    robot_dyn.m             DH model + link masses/inertias from the CAD
    verify_dynamics.m       Checks robot_dyn / rne_dh torques against Simscape; prints PASS
    rne_dh.m, dyn_params.m  Toolbox-free inverse dynamics used by the controller
    actuator_params.m       Stepper, gearbox, friction and encoder data per joint (placeholders)
    motor_torque_limit.m    Stepper pull-out (torque vs. speed) curve
    size_actuators.m        Torque needed vs. torque available per joint, plot to 05_Media
    ref_trajectory.m        Test trajectories: 'hold', 'waypoints', 'fast'
    control_params.m        PID / computed-torque gains (pole placement)
    joint_controller.m      The 1 kHz control law (encoder, velocity estimate, PID or CTC)
    build_arm_control.m     Generates arm_control.slx (torque-driven arm + actuators + controller;
                            arm_control_<n>obj.slx with n free objects, e.g. the 3 Hanoi blocks)
    simulate_controller.m   One closed-loop run -> errors, torques, saturation
    compare_controllers.m   PID vs CTC on all trajectories, table + plots to 05_Media
    robustness_test.m       Both controllers with a wrong model (link masses ±20 %, unknown payload)
    -- tasks: doing actual work --
    workcell.m              Table, gripper (+ airbrush), cube, canvas, Hanoi blocks: sizes, masses, positions
    plan_task.m             Tool moves (straight lines, joint moves, waits) -> joint reference
    task_pick_place.m       Move the cube from A to B, turning it 90 deg
    task_paint.m            Spray the canvas one colour (back-and-forth strokes)
    task_hanoi.m            Tower of Hanoi: move 3 stacked blocks from A to C (7 moves, solved recursively)
    tool_object_forces.m    Gripper hold, table and block-on-block contact (inside arm_control.slx)
    spray_deposit.m         Paint thickness on the canvas from the nozzle's motion
    run_tasks.m             Pick-and-place and painting with PID and computed torque, results + plots
    run_hanoi.m             Tower of Hanoi with PID and computed torque, results + plot
    -- presentation --
    presentation_demo.m     The MATLAB part of the demo, one section per step (opened by demo.cmd)
    animate_arm.m           Renders the arm (CAD meshes, gripper, cube, paint) moving along q(t) to MP4
    record_videos.m         The five backup videos in 05_Media/videos (kinematic demos + the three tasks)
    -- ROS 2 --
    export_urdf.m           Generates the URDF from robot_dh, the CAD part poses/masses and the drives
    verify_urdf.m           Checks the URDF against robot_dh / robot_dyn and the meshes; prints PASS
    export_ros_task.m       Hanoi plan + blocks -> eduarm_bringup (hanoi_task.json, worlds/eduarm_hanoi.sdf)
  ros2_ws/                  ROS 2 Jazzy workspace (sources; built in WSL, see below)
    step_to_stl.sh          STEP parts -> STL meshes (metres, part frames), run in WSL
    src/eduarm_description/ URDF (generated) + xacro, ros2_control block, gripper, meshes, RViz,
                            display.launch.py
    src/eduarm_bringup/     Gazebo Harmonic simulation: controllers.yaml, sim.launch.py, demo_trajectory.py,
                            gui.config (window layout), worlds/eduarm_record.sdf + record_gazebo_video.sh,
                            Tower of Hanoi (hanoi.launch.py, hanoi_task.py, worlds/eduarm_hanoi.sdf)
  web_sim/                  Browser 3D simulator (three.js): sliders, IK gizmo, 8 IK configurations,
                            trajectories, singularities; pick-and-place, painting and Tower of Hanoi
                            in closed loop
                            with PID / computed torque (port of the MATLAB model); check.html self-test
04_Docs/
  Proposal.docx             Report draft in the department format (title filled in, body still template text)
  Proposal_Template.docx    Blank department template (format reference)
  Controller_Design.md      Walkthrough of the dynamics, actuator model and controllers, with results
05_Media/
  controller/               Actuator sizing and controller comparison plots, results CSV
  tasks/                    Pick-and-place, painting and Tower of Hanoi results and plots
  web_sim/                  Screenshots of the web simulator's Tasks panel
  videos/                   Backup videos for the presentation (MP4, Git LFS)
06_Releases/                (planned) submitted deliverables as PDF, YYYY-MM-DD_<Deliverable>.pdf
demo.cmd, demo.ps1          Presentation menu: double-click demo.cmd
```

## Robot at a glance

| Joint | Function | Axis (arm straight up) | Simscape block |
|---|---|---|---|
| J1 | Base yaw | vertical | Revolute2 |
| J2 | Shoulder pitch | horizontal, 0.185 m above floor | Revolute |
| J3 | Elbow pitch | horizontal, 0.550 m above J2 | Revolute1 |
| J4 | Forearm roll | along forearm | Revolute5 |
| J5 | Wrist bend | across forearm, 0.550 m from J3 | Revolute4 |
| J6 | Flange roll | along forearm, flange face 0.100 m past J5 | Revolute3 |

- Reach about 1.2 m from the shoulder; 1.385 m tall when straight up. This full size is intended.
- The CAD part names do not match the motion: `Wrist_yaw` is the wrist *bend* (J5), `Wrist_pitch` is the
  rotating *flange* (J6).
- **Spherical wrist** (J4, J5, J6 meet at one point) in the MATLAB models. See the wrist-offset note below.

### DH parameters (standard DH, metres / radians)

| i | d | a | alpha | offset |
|---|---|---|---|---|
| 1 | 0.185 | 0 | -pi/2 | 0 |
| 2 | 0 | 0.55 | 0 | -pi/2 |
| 3 | 0 | 0 | +pi/2 | +pi/2 |
| 4 | 0.55 | 0 | +pi/2 | 0 |
| 5 | 0 | 0 | -pi/2 | 0 |
| 6 | 0.10 | 0 | 0 | 0 |

- Base frame: centre of the base's floor face, z up. Tool frame: centre of the flange face.
- `q = zeros(1,6)` is the CAD pose (arm straight up). Joint directions match Simscape.
- Simscape joint angles: `q_sim = q + cfg.qSimHome` with
  `cfg.qSimHome = [-55.5, 0, 180, 0, 0, -0.073]` deg (Simscape's elbow zero is "folded back").
- Simscape World is Y-up; `cfg.T_world_base` converts DH-frame poses into World coordinates.
- The Transform Sensor in `Assem1.slx` measures the bottom of the flange, 0.05 m behind the tool frame
  (`cfg.T_tool_sensor`).

`verify_dh.m` confirms this model against the Simscape model (errors ~1e-14 m).

### Wrist-offset patch (temporary)

The SolidWorks assembly still mounts `Wrist_yaw` 50 mm to the side, so J6 is off the forearm axis. That
will be fixed in SolidWorks. Until then the MATLAB side is already corrected:
- `robot_dh.m` uses d5 = 0;
- `Assem1_DataFile.m` is patched: `RigidTransform(10)` (`F[Wrist_roll-1:-:Wrist_yaw-1]`) z = +25 mm,
  was −25 mm. In Mechanics Explorer the Wrist_yaw part overlaps Wrist_roll visually; the kinematics are correct.

After re-exporting the **fixed** CAD, delete nothing and just run `verify_dh`. It should pass with d5 = 0.
If you re-export the **unfixed** CAD, the offset comes back: set d5 = 0.05 in `robot_dh.m`.

## Getting started

Requirements: MATLAB R2024b with Simulink, Simscape, Simscape Multibody, and
[Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox/) (Peter Corke, `SerialLink`).

```matlab
cd 03_Software/matlab_sim
verify_dh          % check, prints PASS (errors out on FAIL)
circle_down        % tool pointing down near the base, base sweeps a full circle
test               % IK through 4 waypoints, plays the motion in Mechanics Explorer
run_kinematics     % IK + Jacobian for a single pose

verify_dynamics    % dynamics check, prints PASS
size_actuators     % motor/gearbox torque check + plot
compare_controllers % builds arm_control.slx if needed, PID vs computed torque (~10 min)
robustness_test    % both controllers with a wrong model / unknown payload (~20 min)
run_tasks          % pick-and-place and spray painting, PID vs computed torque (~40 min)
run_hanoi          % Tower of Hanoi, PID vs computed torque (~1 h)
r = simulate_controller('ctc', 'waypoints');   % one run; see the returned struct
```

Each motion script is standalone: it builds the model, solves IK, creates `q_traj` and runs the simulation.
Always send joint angles to Simscape through `cfg.toSim(q)`; never feed DH angles directly.

> **Rotation gotcha:** with the Phased Array Toolbox installed, its `rotx/roty/rotz` (degrees) shadow the
> Robotics Toolbox ones, so RTB's `trotx(pi)` silently rotates by pi **degrees**. Use `tr_rot('x', a)`
> (radians) in this project. Check with `which -all rotx`.

### ROS 2 Jazzy (WSL)

Packages: `ros-jazzy-desktop`, `ros-jazzy-ros-gz`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`,
`ros-jazzy-gz-ros2-control`, `ros-jazzy-moveit`, `ros-jazzy-pick-ik`, and `gmsh` for the meshes.
The workspace sources live in this repository; they are built in the Linux file system:

```bash
mkdir -p ~/eduarm_ws && ln -s /mnt/c/<path to repo>/03_Software/ros2_ws/src ~/eduarm_ws/src   # once
cd ~/eduarm_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
source install/setup.bash
ros2 launch eduarm_description display.launch.py      # RViz + joint sliders
ros2 launch eduarm_bringup sim.launch.py              # Gazebo + ros2_control (+ RViz); gui:=false headless
ros2 run eduarm_bringup demo_trajectory.py            # in a 2nd terminal: arm moves through 5 poses

ros2 launch eduarm_bringup hanoi.launch.py            # Gazebo with the table and the 3 blocks
ros2 run eduarm_bringup hanoi_task.py                 # in a 2nd terminal: solves the tower (~2 min)
```

The URDF is generated, never edited by hand: in MATLAB run `export_urdf` then `verify_urdf` (must print
PASS). After a SolidWorks re-export also run `bash 03_Software/ros2_ws/step_to_stl.sh` in WSL first.
Additions such as ros2_control or a gripper go in `urdf/eduarm.urdf.xacro`.

In Gazebo the joints take position commands from `joint_trajectory_controller` at 1 kHz (1 ms physics
step). Holding the demo's "ready" pose, Gazebo's joint torques equal MATLAB's `gravload` within 0.1 %
(J2 −51.86 N·m, J3 −26.19 N·m), so the URDF's masses reach the physics engine correctly. In WSL the
simulation runs at about 0.6-0.7× real time. If a `ros2 topic/control ...` command hangs, run
`ros2 daemon stop` and retry. If nodes can't see each other at all (the spawner waits forever for
`robot_description`, or `hanoi_task.py` says `arm_controller is not running`), Fast DDS discovery is
failing in WSL: `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` in every terminal fixes it (Cyclone DDS
comes with `ros-jazzy-desktop`).

**Tower of Hanoi in Gazebo.** The arm has a gripper here too: a palm and two fingers driven by a
`gripper_controller` (`eduarm.gripper.xacro`). Gazebo's physics can't hold a block by finger friction
reliably at 1 ms steps, so the fingers close on the block and then a fixed joint is attached between
the flange and the block (Gazebo's `DetachableJoint`), and detached when the fingers open. That is the
same idea as the spring-damper grip in MATLAB. `hanoi_task.py` replays the joint path MATLAB planned
(`export_ros_task` writes it to `config/hanoi_task.json`), and at the end reads where the blocks really
are and checks they stand on C within 5 mm. Verified: SOLVED, blocks within 1.4 mm of their place.

### Web simulator (browser)

An interactive 3D view of the arm for teaching: joint sliders, drag the tool to solve the IK, all 8
arm configurations of a pose, joint vs straight-line trajectories, singularities and the workspace.
Its Tasks panel runs pick-and-place, painting and the Tower of Hanoi in closed loop with the PID or
the computed-torque controller, a JavaScript port of the MATLAB model that gives the same results, and
plays them back with the gripper, cube, blocks and paint.

**Live version: <https://sami0-2.github.io/6dof-educational-robot/>** (GitHub Pages, published by `.github/workflows/pages.yml` on every push
that changes the page). It needs a WebGL browser; nothing is installed.

![Web simulator, pick-and-place with both controllers](05_Media/web_sim/web_tasks_pick_place.jpg)

To run it locally, serve `03_Software` and open the page (details in `03_Software/web_sim/README.md`):

```powershell
cd 03_Software
python -m http.server 8765 --bind 127.0.0.1
```

Then open <http://localhost:8765/web_sim/>. The self-test is <http://localhost:8765/web_sim/check.html>
and must print PASS.

### Presentation demo

Double-click `demo.cmd` in the repository root. It opens a menu that starts each part of the demo in
order: the SolidWorks assembly, MATLAB with `presentation_demo.m` open (run its sections one at a time with
Ctrl+Enter), the result plots, RViz, Gazebo and its demo motion, the Tower of Hanoi in Gazebo (H, then
T), and the backup videos. Choose **0** once,
a few minutes before the talk: it stops leftover simulations, resets the ROS 2 daemon and builds the
workspace. The long controller and task simulations (10-40 min) are not run live; their saved plots and
the videos stand in for them.

Backup videos (`05_Media/videos/`, in case a live step fails):

| Video | Made by | Shows |
|---|---|---|
| `simscape_waypoints.mp4` | `record_videos('waypoints')` | IK through four waypoints (`test`) |
| `simscape_circle_down.mp4` | `record_videos('circle_down')` | Tool pointing down, base turns 360° (`circle_down`) |
| `simscape_pick_place.mp4` | `record_videos('pick_place')` | Pick-and-place, computed torque, closed loop |
| `simscape_paint.mp4` | `record_videos('paint')` | Spray painting the canvas, closed loop |
| `simscape_hanoi.mp4` | `record_videos('hanoi')` | Tower of Hanoi, computed torque, closed loop |
| `gazebo_demo.mp4` | `ros2 run eduarm_bringup record_gazebo_video.sh` (WSL) | `demo_trajectory.py` in Gazebo |
| `gazebo_hanoi.mp4` | `ros2 run eduarm_bringup record_gazebo_video.sh "" hanoi` (WSL) | `hanoi_task.py` in Gazebo |
| `web_pick_place_ctc.mp4` | web simulator, `js/recorder.js` | Pick-and-place, computed torque, real time, with the tool-error chart |
| `web_paint_ctc.mp4` | web simulator, `js/recorder.js` | Spray painting, computed torque (2× speed): an even coat |
| `web_paint_pid.mp4` | web simulator, `js/recorder.js` | Spray painting, PID (3× speed): the tool lags up to 42 mm, the coat is patchy |

`record_videos` renders the CAD meshes with MATLAB graphics (Mechanics Explorer's own recorder,
`smwritevideo`, needs its window open and cannot set the camera from code). The task videos replay a
`simulate_controller` run (pick-and-place ~3 min, painting ~15 min, Hanoi ~30 min);
`record_videos(names, true)` re-renders from the last run without simulating again (`run_hanoi` leaves its
computed-torque run there too). The Gazebo videos come from a fixed camera in
`worlds/eduarm_record.sdf` / `eduarm_hanoi.sdf` and run headless (about 2 and 6 min). The `web_*` videos are rendered frame by
frame from the browser simulator (see "Recording videos" in `03_Software/web_sim/README.md`).

### Re-exporting from SolidWorks

1. In SolidWorks: *Tools → Simscape Multibody Link → Export → Simscape Multibody* into `03_Software/matlab_sim`.
2. If joints or frames changed, regenerate the model with `smimport('Assem1.xml')`, re-add the
   From Workspace / Demux / Simulink-PS input chain, and re-run `verify_dh`. If it fails, update
   `robot_dh.m` (geometry or `qSimHome`).
3. Run `scale_smidata_mass` (the export resets every part to 1000 kg/m³), then `verify_dynamics`.
   `simulate_controller` rebuilds `arm_control.slx` by itself when `Assem1.slx` is newer.

## Roadmap: what's missing for a complete project

Scope: simulation in **MATLAB/Simscape** and **ROS 2 Jazzy** (WSL); actuators modelled as steppers +
gearbox + magnetic encoder.

**Mechanical / CAD**
- [ ] Fix the wrist offset in SolidWorks, re-export, run `verify_dh`
- [ ] Assign real materials. For now the CAD masses are scaled uniformly to 50 kg, the NEURA MAiRA's weight
      (`scale_smidata_mass`), so the dynamics are the right size but the mass distribution is a placeholder
- [ ] End effector in the CAD (the simulation has a two-finger gripper with an airbrush, `workcell.m`)
- [ ] Joint ranges of motion in the CAD (MATLAB side done: MAiRA-based limits in `robot_dh` `cfg.qlim`,
      enforced by IK, reference trajectories and hard stops in `arm_control.slx`)
- [ ] Elbow clearance: upper arm and forearm are in line, so they collide when folded tight
- [ ] Gearbox and motor envelopes in the CAD (sized: NEMA 34 at J1/J3, NEMA 42 at J2, NEMA 17 at J4-J6;
      about 17 kg of motors, see `actuator_params.m`)

**MATLAB / Simscape**
- [x] Verified DH model, IK, trajectory playback
- [ ] Workspace, singularity and manipulability analysis (interactive version in `web_sim`; MATLAB plots still missing)
- [x] Dynamics: link masses from CAD, RNE model verified against Simscape torques (`verify_dynamics`)
- [x] Actuator sizing: stepper pull-out curve × gear ratio vs. required torque (`size_actuators`);
      generic motor data, resized for the 50 kg arm (NEMA 34 / 42 / 17, 15:1 and 10:1 planetary)
- [x] Torque-driven plant with actuator models (`build_arm_control` → `arm_control.slx`)
- [x] Joint control: PID + gravity compensation and computed torque, with encoder quantisation,
      velocity estimation, 1 kHz sampling, torque limits (`compare_controllers`)
- [x] Tracking metrics and plots (`05_Media/controller`)
- [ ] Re-run sizing and comparison with real materials and the chosen motors' datasheets
- [x] Robustness: wrong link masses (±20 %) and unknown payload (`robustness_test`)
- [x] Tasks: pick-and-place and spray painting with a simulated gripper (`run_tasks`)
- [x] Tower of Hanoi: 3 blocks, 7 moves, stacking contact (`run_hanoi`; also in Gazebo and the web simulator)
- [ ] Gearbox backlash and elasticity; wrong friction / centre-of-mass in the controller model

**ROS 2 Jazzy**
- [x] URDF/xacro generated from `robot_dh.m` (same zero pose, axes, limits, CAD inertia), meshes from the
      STEP files (`export_urdf`, `verify_urdf`)
- [x] RViz visualisation (`robot_state_publisher`, `joint_state_publisher_gui`)
- [x] `ros2_control` + Gazebo Harmonic (`gz_ros2_control`, `joint_trajectory_controller`, `eduarm_bringup`)
- [ ] Effort-controlled joints with the MATLAB controllers (PID + gravity compensation, computed torque)
      as a ros2_control controller, compared with the MATLAB results
- [ ] MoveIt 2 configuration (planning, collision checking)
- [x] Cross-check: ROS 2 forward kinematics vs `robot_dh.m` (`verify_urdf`, and TF `tool0` matches `fkine`)

**Electronics (`02_Electronics`, specification level)**
- [ ] Motor, gearbox, driver and encoder selection per joint, with datasheets
- [ ] Wiring/block diagram, power budget, BOM and cost (the report's cost section needs it)

**Documentation / project**
- [ ] Project report (Word + PDF) and presentation slides (`04_Docs` is still the template): problem,
      objectives, literature, method, results, conclusion, references
- [x] Figures and backup videos in `05_Media`, one-click presentation demo (`demo.cmd`)
- [ ] Deliverables in `06_Releases`
- [x] Version control (git, with Git LFS for SolidWorks/STEP/Simulink/Word files)
- [ ] Remote backup (e.g. a private GitHub repository)
