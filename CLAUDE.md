# CLAUDE.md

Guidance for Claude Code when working in this repository. See README.md for the project overview and
the roadmap of what is still missing.

## What this is
Introduction to Robotics course project (AASTU, Electromechanical Eng.), not a thesis. The assignment: pick a
real working robot and model/recreate it in MATLAB (Peter Corke's RTB) and ROS 2; we chose the NEURA MAiRA.
The web simulator is an extra. The result is a 6-DOF all-revolute robot arm.
SolidWorks CAD → Simscape Multibody export → MATLAB kinematics (Peter Corke Robotics Toolbox, `SerialLink`)
→ controller design in Simulink, and a ROS 2 simulation. Git repository, branch `main`, pushed to
the GitHub repo `origin` = https://github.com/sami0-2/6dof-educational-robot (HTTPS, Git Credential
Manager sign-in; connected 2026-12-20). Binaries (`*.SLDPRT/SLDASM/STEP/slx/docx/stl`) go through Git LFS
(`.gitattributes`). Git for Windows is at `C:\Program Files\Git\cmd`; shells started before its install
need it added to PATH.

## Project decisions (confirmed by the user, 2026-12-16)
- **Size is intentional**: about 1.2 m reach, 1.385 m tall. Don't "fix" it to desktop scale.
- **Scope is simulation**: MATLAB/Simscape **and ROS 2 Jazzy** (installed in the user's WSL). No physical
  build is planned for now.
- **Actuators**: stepper motors + gearboxes + magnetic encoders. Model them that way (torque-speed curve,
  gear ratio, encoder quantisation) when building the controller.
- **Wrist offset**: the user will fix it in SolidWorks. The MATLAB side is already spherical (see the patch below).
- **Reference robot** (user, 2026-12-19): the design is partly based on the NEURA Robotics MAiRA cobot. See below.

## Reference robot: NEURA MAiRA (public data only)
Source: NEURA's preliminary MAiRA datasheets (2022, "Pro" and "Basic/Pro" editions). NEURA publishes no DH
parameters, link lengths, joint torques or drive details, so none of our model comes from MAiRA. Use it only
for sanity checks and for choosing targets (joint limits, speeds), and say so when you do.
- Variants S / M / L: reach 1100 / 1400 / 1600 mm, payload 15-18 / 12-15 / 9-12 kg, mass 49.5-56 kg,
  6 or 7 revolute joints, base Ø 240-252 mm, repeatability ±0.01 mm, IP65, ISO 9409-1-50-7-M6 flange.
  Ours (1.2 m reach, J2 to flange face) sits between S and M.
- Joint ranges and max speeds, 7-axis order A1..A7: ±360° 120°/s, ±120° 120°/s, ±270° 150°/s, ±150° 150°/s,
  ±270° 200°/s, ±160° 200°/s, ±360° (endless opt.) 360°/s. The datasheet gives no 6-axis table. Read with
  MAiRA's roll-pitch alternation, A3 is the upper-arm roll our arm lacks, so ours maps J1..J6 ≈ A1, A2, A4,
  A5, A6, A7. That mapping is an inference, not a NEURA statement.
- In use (user-approved 2026-12-19): those ranges are our joint limits `cfg.qlim`, those speeds are the target
  `cfg.qdMaxRef` (both in `robot_dh.m`; `size_actuators` checks the speeds, nothing enforces them).
- The arm's total mass is scaled to MAiRA's (50 kg, see Mass scaling). Drives resized for it (user-approved
  2026-12-20): J1/J3 NEMA 34 8.5 N·m 15:1, J2 NEMA 42 20 N·m 15:1, J4-J6 NEMA 17 10:1. J2 cannot reach
  MAiRA's 120°/s at full gravity load with any stepper (~300 W needed); that gap is known and accepted
  in the sizing notes of `actuator_params.m`.
- Big difference: MAiRA carries 12-15 kg; our sizing payload is `act.payloadMass = 0.5` kg with stepper
  drives. Don't import MAiRA's payload or change gear ratios to meet its speeds without asking the user.

## Layout
- `01_Hardware/` – SolidWorks files only (`Assem1.SLDASM` + 7 parts). Binary; do not edit.
- `02_Electronics/`, `06_Releases/` – only a README.md each for now (git can't track empty folders).
  `02_Electronics` planned: motor/driver/encoder selection, wiring, power, BOM.
- `05_Media/` – figures; `05_Media/controller/` is written by `size_actuators`, `compare_controllers` and
  `robustness_test`; `05_Media/tasks/` by `run_tasks` and `run_hanoi`; `05_Media/videos/` (MP4, Git LFS) by
  `record_videos`, `eduarm_bringup/scripts/record_gazebo_video.sh` and (`web_*.mp4`) the web simulator's
  `js/recorder.js`; `05_Media/web_sim/` holds screenshots of the web simulator.
- `demo.cmd` / `demo.ps1` (repo root) – the presentation menu (see Presentation demo below).
- `03_Software/matlab_sim/` – the ONLY copy of the MATLAB simulation: `Assem1.xml` export, STEP files,
  `Assem1_DataFile.m` (smiData), `Assem1.slx`, and the scripts. Run MATLAB from this folder.
  (Renamed from `03_Firmware_Code/xml/` on 2026-12-19.) Ask before restructuring `matlab_sim/`.
- `03_Software/ros2_ws/` – the ROS 2 Jazzy workspace sources (see ROS 2 below).
- `03_Software/web_sim/` – browser 3D simulator: kinematics + closed-loop tasks (see Web simulator below).
- `04_Docs/` – `Proposal.docx` (report draft, still template text) and `Proposal_Template.docx` (blank department
  template, used as a format reference).
  PDF exports are not kept here; submitted PDFs go to `06_Releases/` as `YYYY-MM-DD_<Deliverable>.pdf`.

## Scripts (`03_Software/matlab_sim/`)
- `robot_dh.m` – DH model + Simscape mapping. `[robot, cfg] = robot_dh()`. Single source of truth.
- `verify_dh.m` – checks DH vs the smiData joint chain AND real Simscape runs. Must print PASS; on FAIL it
  calls `error`, so `matlab -batch "verify_dh"` exits non-zero.
- `ik_robust.m` – multi-start IK, returns the solution nearest the seed. Use it instead of plain `ikine`.
- `tr_rot.m` – `tr_rot('x'|'y'|'z', radians)` 4x4 rotation.
- `circle_down.m`, `test.m`, `run_kinematics.m` – standalone motion demos; each sets `q_traj` and runs `Assem1`.
- `sm_part_poses.m` – World pose of each CAD part along the Simscape joint chain (shared by the verify scripts).
- `scale_smidata_mass.m` – scales the smiData mass properties to `cfg.massRef` (see Mass scaling).
- `export_urdf.m`, `verify_urdf.m` – generate and check the ROS 2 URDF (see ROS 2).
- `animate_arm.m`, `record_videos.m`, `presentation_demo.m` – presentation (see Presentation demo).
- `export_web_params.m` – writes `web_sim/data/eduarm_params.json` (see Web simulator).

## Dynamics and control (walkthrough: `04_Docs/Controller_Design.md`)
- `robot_dyn.m` – `robot_dh` + link m/r/I from smiData (link i = part moved by joint i). `verify_dynamics.m`
  must print PASS (Simscape torques vs `robot.rne` vs `rne_dh`).
- `rne_dh.m` + `dyn_params.m` – toolbox-free RNE (codegen-ready) used inside Simulink. Adds rotor inertia
  `Jr = Jm*G^2` and joint-side friction. Keep it in sync with RTB `rne` (Check 3 of `verify_dynamics`).
- `actuator_params.m` – all actuator data; motor values are generic placeholders, not a datasheet.
  Encoders are 14-bit on the MOTOR shaft (joint resolution 2*pi/(2^14*G)). Controller commands motor torque
  (closed-loop stepper driver), limited by the pull-out curve `motor_torque_limit.m`.
- `size_actuators.m` – static (gravity + payload) and dynamic torque check of each motor + gearbox against
  `motor_torque_limit`, plus whether each joint reaches its `cfg.qdMaxRef` speed while holding its worst
  gravity torque; plots to `05_Media/controller/`.
- `ref_trajectory(name, dt)` – reference q/qd/qdd for `'hold'`, `'waypoints'` (the `test.m` route), `'fast'`.
- `joint_controller.m` – the 1 kHz controller (encoder quantisation, velocity estimate, PID + gravity
  compensation or computed torque); `control_params(type, bandwidthHz)` gives its gains (`ctrl`), tuned by
  pole placement (three poles at -2*pi*bandwidth, default 4 Hz).
- `arm_control.slx` is GENERATED by `build_arm_control.m` from `Assem1.slx` and git-ignored. Never edit it by
  hand; change the build script. `build_arm_control(nObj)` is a function: nObj free objects (default 1, the
  cube) → `arm_control.slx`, otherwise `arm_control_<n>obj.slx` (Hanoi: 3); `simulate_controller` picks and
  rebuilds the right one from `ref.objects`. Its joints are torque-input; each actuator is a Simscape rotational network
  (Ideal Torque Source + Inertia Jr + Rotational Friction) joined to the joint by a Rotational Multibody
  Interface. Don't feed sensed joint acceleration back into joint torque with PS blocks: Simulink then sees an
  algebraic loop and runs ~5x slower. Joint hard stops sit at `cfg.qlim` (workspace `qlim_sim_deg`, Simscape
  angles, set by `simulate_controller`, which also rebuilds the model when it is older than its sources).
- The controller block gets Simscape angles and subtracts `ctrl.qSimHome` itself; everything else is DH.
- Simulink struct parameters (`ctrl`, `act`) must be numeric: `simulate_controller` removes the text fields
  `ctrl.name` and `act.motorName` by name, so a new text field must be removed there too.
- `simulate_controller(type, traj[, bandwidthHz[, opts]])` runs one case (`'pid'|'ctc'` × `'hold'|'waypoints'|'fast'`);
  `compare_controllers` runs all six (~10 min) and writes
  `05_Media/controller/`. One run is ~30-60 s plus MATLAB start-up.
- Robustness: `opts.model` is the controller's BELIEF (`control_params` 3rd arg: `massScale` on link m/I,
  known `payloadMass`); `opts.payloadMass` is the payload really on the simulated arm (workspace
  `payload_mass`/`payload_pos`, a point mass on J6's follower frame, the same frame as the Transform Sensor;
  that frame is the part's `F` port, not the part origin; `sm_part_poses` 3rd output). `robustness_test`
  runs all cases (~20 min).

## Tasks (pick-and-place, painting, Tower of Hanoi; walkthrough section 7 of `04_Docs/Controller_Design.md`)
- `workcell.m` holds every task number: table height, tool (two-finger gripper + airbrush in the palm, 0.3 kg),
  cube (50 mm, 0.2 kg: tool + cube = the 0.5 kg design payload), canvas, spray, contact/grip stiffness, and
  `W.hanoi` (3 blocks 80/65/50 mm × 40 mm, wood, spots A/B/C, grasp 10 mm above the centre).
  The tool and objects exist ONLY in the simulation (`build_arm_control` section 2c); the CAD has no end effector.
- The tool is on the arm in EVERY `arm_control*.slx` run, and the controller always knows its mass
  (`control_params` C.P); C.Pobj adds the cube, and `joint_controller(ref, q, load, C)` blends the two with
  the load fraction `grip * m(held object) / W.obj.mass` (exact: RNE is linear in payload mass). Events
  input of the model = [grip fingerPos held load]. In the one-object model the cube always sits at the pick
  spot; it is only touched in the pick-and-place task.
- `plan_task(steps, tcp0, name)` is the task layer: steps of type 'joint' / 'line' / 'wait' on TCP poses
  `[x y z yaw]` with the tool pointing DOWN, optional `obj` (which object the gripper is on → `ref.held`);
  IK at 100 Hz (Newton, seeded), clamped spline to 1 kHz. Its output is a ref struct that
  `simulate_controller` accepts in place of a trajectory name (with `ref.grip`, optional `ref.held`,
  `ref.objects` = dims/mass/color/graspOff/p0/yaw0; default one cube).
- `task_hanoi(n)` solves the puzzle recursively (2^n-1 moves), keeps the stacks and checks the rule;
  `run_hanoi` (~1 h) writes `05_Media/tasks/hanoi_results.csv` + `hanoi.png` and leaves its CTC run in
  tempdir for `record_videos('hanoi', true)`.
- Gripping is a force law, not a constraint: `tool_object_forces.m` (continuous MATLAB Function in the model)
  = table penalty contact per object + block-on-block contact (footprint overlap, equal and opposite) +
  spring-damper from the held object to the grasp pose, scaled by the gripper command, with the equal and
  opposite wrench on the TCP. Sensors and forces are in the Simscape World frame (Y up). Signals are 3N / 9N
  vectors (N objects); with one object and graspOff 0 it gives exactly the old cube numbers.
- Simulation speed: about 12 s of wall time per simulated second (3 objects: ~30 s); `run_tasks` takes ~40 min.

## Kinematics: rules that must hold
- DH `q = 0` is the CAD pose (arm straight up). Simscape angles are `cfg.toSim(q) = q + cfg.qSimHome`,
  `qSimHome = [-55.5 0 180 0 0 -0.073]` deg. Never feed DH angles straight into `q_traj`.
- Joint order everywhere is J1..J6 = base yaw, shoulder, elbow, forearm roll, wrist bend, flange roll.
  Simscape blocks: Revolute2, Revolute, Revolute1, Revolute5, Revolute4, Revolute3. Demux outputs 1..6 are
  already wired in that order.
- Part names are misleading: `Wrist_yaw` part = J5 wrist bend, `Wrist_pitch` part = J6 flange roll.
- Wrist is spherical in MATLAB (d5 = 0). Use `ik_robust(robot, T, q0)`.
- Joint limits (DH angles, symmetric about q = 0): ±360, ±120, ±150, ±270, ±160, ±360 deg, `cfg.qlim` and
  `robot.qlim`. `ik_robust` only returns solutions inside them; `ref_trajectory` errors outside them.
- NEVER use RTB `trotx/troty/trotz/rotx/roty/rotz` here: the Phased Array Toolbox's degree-based `rotx/roty/rotz`
  shadow them, so `trotx(pi)` rotates pi DEGREES with no error. Use `tr_rot`.
- J5's axis points opposite to J2/J3: for a planar pose with q4 = 0, tool pitch = q2 + q3 - q5.
- Elbow fold: q3 = 0 is straight, |q3| near 180 deg is folded; links are in line in the CAD, so warn below ~45 deg.
- In RTB, `Link([theta d a alpha])` ignores theta for revolute joints. Use the `'offset'` option.
- Frames: DH base is Z-up; Simscape World is SolidWorks Y-up (`cfg.T_world_base`). The Transform Sensor
  measures the Wrist_pitch part origin (flange bottom), `cfg.T_tool_sensor` from the tool frame.
- The URDF uses the same zero pose, joint axes/directions and frames as `robot_dh.m`; it is generated from
  it by `export_urdf` and checked by `verify_urdf` (see ROS 2).
- After any change to geometry, `robot_dh.m`, or the export, run `verify_dh` and require PASS.

## Wrist-offset patch (temporary, until the CAD is fixed)
- The CAD mounts Wrist_yaw 50 mm sideways. `Assem1_DataFile.m` is patched: `smiData.RigidTransform(10)`
  (`F[Wrist_roll-1:-:Wrist_yaw-1]`) translation z = **+25** mm (exported value −25). Together with the mass
  scaling below, the only edits to smiData; change only numbers in that file, never structure.
- Re-export of the FIXED CAD: no patch needed, d5 stays 0, run `verify_dh`.
- Re-export of the UNFIXED CAD: the patch is lost; either re-apply it or set d5 = 0.05 in `robot_dh.m`.

## Mass scaling (until real materials and drives are in the CAD)
- smimport computes every part at 1000 kg/m³ (7.95 kg total). `scale_smidata_mass` multiplies mass, MoI and PoI
  of every Solid by one factor (CoM unchanged) so the total equals `cfg.massRef = 50` kg, the MAiRA weight
  (48-53 kg). Factor 6.29, i.e. one density of ~6300 kg/m³ standing in for structure + motors + gearboxes.
  Moving links: 2.64 / 7.51 / 5.91 / 0.97 / 0.97 / 0.62 kg (18.6 kg); the 31.4 kg base carries no load.
- Every re-export brings back 1000 kg/m³: run `scale_smidata_mass` (idempotent), then the verify scripts.
  `verify_dynamics` Check 0 FAILs while the total differs from `cfg.massRef`.
- Once SolidWorks has real materials (and motor/gearbox bodies), drop the scaling: set `cfg.massRef` to the
  exported total or remove Check 0. Ask the user first.

## Simscape model facts (`Assem1.slx`)
- Joints: motion input (from `q_traj` via From Workspace → Demux → Simulink-PS, unit `1` = rad),
  torque computed automatically. Position and velocity sensing are on but unconnected. No limits or damping
  (motion input would fight them; the limits live in `arm_control.slx`).
- Gravity [0 -9.80665 0] (Y-up). Model workspace loads `Assem1_DataFile.m` by relative name.
- Mass properties come from smiData, scaled to 50 kg total (see Mass scaling). Still placeholders: no real
  materials or drive masses in SolidWorks.

## Running MATLAB from the shell
MATLAB R2024b with Simscape Multibody and RTB is installed:
`& "C:\Program Files\MATLAB\R2024b\bin\matlab.exe" -batch "verify_dh"` (run from `03_Software/matlab_sim`).
Startup takes ~1 min; give commands a long timeout. Don't save `Assem1.slx` unless the change is intended.
ROS 2 Jazzy runs in the user's WSL (Gazebo Harmonic is the matching simulator).

## ROS 2 (`03_Software/ros2_ws/`, WSL Ubuntu-24.04)
- Installed (2026-12-20): ros-jazzy-desktop, ros_gz, ros2_control + ros2_controllers, gz_ros2_control,
  MoveIt 2 (+ setup assistant, pick_ik), pinocchio, gmsh. rosdep initialised. The user's sudo asks for a
  password: run apt as `wsl -d Ubuntu-24.04 -u root -e ...`, never with their password.
- Build: WSL `~/eduarm_ws/src` is a symlink to the repo's `03_Software/ros2_ws/src`; build there with
  `colcon build --symlink-install` (build/install/log stay in Linux). `~/ros2_ws` and `~/tutorial_ws` in WSL
  are the user's OLDER, separate workspaces (`arm_description` skeleton): don't build or change them.
- `eduarm_description`: `urdf/eduarm.urdf` is GENERATED by `matlab_sim/export_urdf.m` from `robot_dh`,
  smiData (part poses at q = 0 via `sm_part_poses`, masses) and `actuator_params` (effort = G*eta*Tpull0,
  velocity = `cfg.qdMaxRef`, damping/friction = B/Tc). Never hand-edit it; `verify_urdf.m` must print PASS
  (needs the Robotics System Toolbox: FK vs `fkine`, limits, inverse dynamics vs `robot_dyn` rne, meshes vs
  CAD volume/CoM). Re-run both after any change to `robot_dh`, the export, the mass scaling or the drives.
  Hand-written additions (ros2_control, Gazebo, gripper) go in `urdf/eduarm.urdf.xacro`, which includes it
  and is what launch files load.
- URDF frames: link frames sit on their joint axis with axes parallel to `base_link` at q = 0 (joint
  origins are pure translations). `base_link` = DH {0} (massless root, KDL needs it), Base part on
  `base_link_inertia`, `link1..link6` = parts moved by `joint1..joint6`, `tool0` = DH {6} (flange face).
- Meshes: `ros2_ws/step_to_stl.sh` (run in WSL) converts the STEP files to STL in metres in the part frame.
  Re-run it after every SolidWorks export. They show the CAD's 50 mm wrist offset as an overlap, like
  Mechanics Explorer.
- View: `ros2 launch eduarm_description display.launch.py` (RViz + joint sliders). Hand-published
  `/joint_states` need `header: {stamp: now}`: TF drops stamp-0 data.
- xacro args of `eduarm.urdf.xacro`: `hardware:=none|gazebo|mock` (`eduarm.ros2_control.xacro`: position
  command, position/velocity/effort state per joint; gazebo also adds the `world` link and the
  gz_ros2_control plugin), `controllers_file:=` (needed with gazebo) and `blocks:=N` (gazebo: a
  DetachableJoint link6 → block<i>/link per block, topics `/eduarm/block<i>/attach|detach`; it attaches
  at startup, so detach first). The gripper (`eduarm.gripper.xacro`, matching `workcell`'s tool: palm
  `tool_palm`, prismatic `finger_left/right_joint` 0 = open .. 0.03 m closing travel, `tcp` link) is
  always included; `gripper_controller` = JointGroupPositionController on both fingers.
- `eduarm_bringup`: `sim.launch.py [gui:=false] [rviz:=false]` = Gazebo `empty.sdf` (1 ms step) + /clock
  bridge + robot_state_publisher + spawn + spawners (joint_state_broadcaster, then arm_controller = JTC,
  position, `config/controllers.yaml`, 1 kHz). GZ_SIM_RESOURCE_PATH is set in the launch file (meshes).
  `demo_trajectory.py` sends home → ready → left → right → ready → home (tool down) and checks the result.
  Verified 2026-12-20: SUCCESS, final error < 1e-7 rad; ready-pose joint efforts = MATLAB `gravload`
  within 0.1 %. Runs at ~0.6-0.7× real time in WSL.
- Tower of Hanoi: `hanoi.launch.py` = sim.launch.py with `worlds/eduarm_hanoi.sdf` and `blocks:=3` + a bridge
  for attach/detach and `/model/block<i>/pose` (each block has a PosePublisher). `hanoi_task.py` replays
  `config/hanoi_task.json` (the MATLAB plan, 50 Hz) through JTC in pieces split at grip changes (last point
  velocity must be exactly 0, or JTC rejects the goal), closes the fingers then attaches (opens after
  detaching), and checks the final block poses (5 mm). The JSON and `eduarm_hanoi.sdf` are GENERATED by
  `matlab_sim/export_ros_task.m` (world from `worlds/eduarm_hanoi.sdf.in`); re-run it after changing
  workcell or task_hanoi. Verified 2026-12-21: SOLVED, blocks within 1.4 mm.
- `sim.launch.py world:=<file>` (default `empty.sdf`); the GUI uses `config/gui.config` (Gazebo's default
  layout + framed camera + VideoRecorder button, which has NO service: it can only be clicked).
  `worlds/eduarm_record.sdf` = empty world (still named `empty`) + Sensors system + a fixed camera with
  CameraVideoRecorder (`/camera/record_video`, sim time); `scripts/record_gazebo_video.sh` uses it headless.
  Gazebo encodes into a temp file in its CURRENT folder, then moves it: from `/mnt/c` to `/tmp` that move
  fails (cross-device), so start it from a Linux folder (the script does `cd /tmp`).
- Testing from the shell: use your own `ROS_DOMAIN_ID` (not 0, the user's) AND your own `GZ_PARTITION`
  (Gazebo transport ignores the ROS domain), start `ros2 launch` with `setsid` and stop it by process group;
  never `pkill -f "gz sim"` (the user may have a simulation running). Leftovers make spawners talk to the
  old controller_manager. In WSL (mirrored networking) Fast DDS discovery stopped working on 2026-12-21:
  even talker/listener don't connect. `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` works. `ros2 launch` output
  to a file is block-buffered, so don't poll the log for readiness. A hung `ros2` CLI = stale daemon:
  `ros2 daemon stop`.

## Presentation demo (`demo.cmd`, walkthrough in README.md "Presentation demo")
- `demo.cmd` runs `demo.ps1` (menu, PowerShell 5.1, ASCII only, CRLF): 0 prepare (stop leftovers, ros2 daemon
  stop, colcon build), SolidWorks, MATLAB opening `presentation_demo.m` (one `%%` section per step), plots,
  RViz / Gazebo in their own windows, `demo_trajectory.py`, stop, play a video, GitHub. ROS commands run
  through `wsl -d Ubuntu-24.04 -- bash -c '<source both setups> && ...'`.
  `record_gazebo_video.sh [out.mp4] [demo|hanoi]`; it refuses to start when a world already runs in the same
  GZ_PARTITION.
- `animate_arm(file, t, q, opts)` renders STL meshes at `sm_part_poses` (invisible figure, VideoWriter MP4)
  with optional work cell, gripper, cube or N objects (`objP`/`objR`/`objects`/`pegs`/`held`), spray track. Used instead of `smwritevideo`, which writes nothing
  in `-batch`, returns before the file is written and can't set Mechanics Explorer's camera (it was sideways).
- `record_videos(names, reuse)`: 'waypoints' and 'circle_down' `evalin('base', script)` and read `t`/`q_all`;
  'pick_place', 'paint' and 'hanoi' run `simulate_controller('ctc', task_*())` and cache `ref`/`r` in tempdir
  (`reuse = true` re-renders from it).

## Web simulator (`03_Software/web_sim/`, walkthrough in its README.md)
- Static page, no build: ES modules + three.js 0.170 from the jsDelivr CDN (import map in `index.html`).
  Serve `03_Software` over http (`python -m http.server 8765 --bind 127.0.0.1`, or the `web_sim` entry
  of `.claude/launch.json`); it fetches `../ros2_ws/src/eduarm_description/` (URDF + STL meshes).
- `js/kinematics.js` mirrors `robot_dh.m` by hand (`DH`, `QLIM`, `QD_MAX`): change it with `robot_dh.m`.
  IK there is closed-form (Pieper, 8 solutions, wrapped into the limits nearest the seed).
- Meshes are placed by the URDF chain (`js/urdf.js`), all numbers come from the DH model.
  `check.html` must print PASS (DH vs URDF, joint axes, limits, IK round trip, |det J| formula).
- Tasks panel (`js/dynamics.js`, `planner.js`, `spray.js`, `sim.js`, `sim_worker.js`, `tasks_ui.js`) is a
  hand port of the closed loop: `rne_dh`, `joint_controller`, `control_params`, `motor_torque_limit`,
  `plan_task`, `task_*`, `tool_object_forces`, `spray_deposit`, `simulate_controller`'s metrics. Change it
  together with them. All its numbers come from `data/eduarm_params.json`, written by
  `matlab_sim/export_web_params.m` (~3 min; also MATLAB reference values, `task_results.csv` and
  `hanoi_results.csv`): re-run it after changes to robot_dyn, actuators, control, workcell or tasks, or after
  `run_tasks` / `run_hanoi`.
- `check.html` also checks RNE/gains/plan/planned paint against that JSON (to rounding) and the six
  closed-loop task runs against the MATLAB results (within ~1.5 %: fixed 0.1 ms step vs ode23t; PID Hanoi
  block positions only to 1 mm: PID lets go while still settling, then table friction decides).
- Published on GitHub Pages (https://sami0-2.github.io/6dof-educational-robot/) by `.github/workflows/pages.yml` on pushes to `main` that touch
  web_sim or eduarm_description's urdf/meshes. The site keeps the `03_Software` layout for `web_sim/` and
  `ros2_ws/src/eduarm_description/{urdf,meshes}` (relative fetches), pulls only those LFS meshes, and
  leaves out `web_sim/tools/`. Pages source must be "GitHub Actions" (repository setting).
- Videos: `tools/capture_server.py` (serves 03_Software + saves POSTed frames) + `js/recorder.js`
  (`recordRun`, from the console) + `tools/frames_to_mp4.m`; steps in web_sim/README.md.
- No collisions between links. `window.eduarm` exposes `K`, `state`, `setQ`, `stepAnim`
  for the browser console. A hidden Claude Browser pane does not run requestAnimationFrame: step
  animations by hand with `eduarm.stepAnim(t0 + t*1000)`, and move task playback with the `tkTime`
  slider (dispatch an `input` event), when testing from there. The worker runs either way.

## Conventions
- SI units in scripts (m, rad, kg). smiData is in mm and kg·mm² as smimport writes it.
- Keep scripts runnable top-to-bottom with `-batch` (no interactive prompts).
- Script/function layout: H1 help block first (`%NAME  One-line summary.`, usage, `See also`), then
  `clear; clc;` for scripts, then numbered `%%` sections. `checkcode` must report no messages.
- `slprj/` and `*.slxc` are Simulink caches, recreated on every run and git-ignored; never commit them.
