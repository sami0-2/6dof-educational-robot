# 6-DOF Educational Robot

**Design and Control of an Open-Architecture 6 Degree of Freedom Educational Manipulator**
BSc thesis project, Department of Electromechanical Engineering, AASTU (Addis Ababa).

A full-size (about 1.2 m reach), six-joint, all-revolute serial arm. It is designed in SolidWorks,
simulated in MATLAB/Simscape Multibody (kinematics with Peter Corke's Robotics Toolbox), and is planned
to be simulated in ROS 2 Jazzy as well. The planned joint drives are stepper motors with gearboxes and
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
  ros2_ws/                  (planned) ROS 2 Jazzy workspace
04_Docs/
  Proposal.docx             Thesis proposal (title filled in, body still template text)
  Proposal_Template.docx    Blank department proposal template
05_Media/                   (planned) figures, renders, videos
06_Releases/                (planned) submitted deliverables as PDF, YYYY-MM-DD_<Deliverable>.pdf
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
```

Each motion script is standalone: it builds the model, solves IK, creates `q_traj` and runs the simulation.
Always send joint angles to Simscape through `cfg.toSim(q)`; never feed DH angles directly.

> **Rotation gotcha:** with the Phased Array Toolbox installed, its `rotx/roty/rotz` (degrees) shadow the
> Robotics Toolbox ones, so RTB's `trotx(pi)` silently rotates by pi **degrees**. Use `tr_rot('x', a)`
> (radians) in this project. Check with `which -all rotx`.

### Re-exporting from SolidWorks

1. In SolidWorks: *Tools → Simscape Multibody Link → Export → Simscape Multibody* into `03_Software/matlab_sim`.
2. If joints or frames changed, regenerate the model with `smimport('Assem1.xml')`, re-add the
   From Workspace / Demux / Simulink-PS input chain, and re-run `verify_dh`. If it fails, update
   `robot_dh.m` (geometry or `qSimHome`).

## Roadmap: what's missing for a complete project

Scope: simulation in **MATLAB/Simscape** and **ROS 2 Jazzy** (WSL); actuators modelled as steppers +
gearbox + magnetic encoder.

**Mechanical / CAD**
- [ ] Fix the wrist offset in SolidWorks, re-export, run `verify_dh`
- [ ] Assign real materials. Masses and inertias currently use the default 1000 kg/m³, so all dynamics are placeholders
- [ ] End effector: no gripper or tool exists yet
- [ ] Joint ranges of motion (no limits anywhere: CAD, Simscape or DH `qlim`)
- [ ] Elbow clearance: upper arm and forearm are in line, so they collide when folded tight
- [ ] Gearbox and motor envelopes in the CAD

**MATLAB / Simscape**
- [x] Verified DH model, IK, trajectory playback
- [ ] Workspace, singularity and manipulability analysis
- [ ] Dynamics: compare RTB `rne` with Simscape computed torques; torque/speed per joint along trajectories
- [ ] Actuator sizing: stepper torque-speed curve × gear ratio vs. required torque (≈15 N·m at the shoulder
      straight out with placeholder masses, before payload and real materials)
- [ ] Torque-driven plant: switch joints from motion input to torque input
- [ ] Joint control: PID → computed torque, with stepper + gearbox + encoder models (quantisation, backlash)
- [ ] Cartesian control / trajectory tracking metrics, plots and results for the thesis

**ROS 2 Jazzy**
- [ ] URDF/xacro matching `robot_dh.m` (same zero pose, axes, limits), meshes exported from SolidWorks
- [ ] RViz visualisation (`robot_state_publisher`, `joint_state_publisher_gui`)
- [ ] `ros2_control` + Gazebo Harmonic (`gz_ros2_control`, `joint_trajectory_controller`)
- [ ] MoveIt 2 configuration (planning, collision checking)
- [ ] Cross-check: ROS 2 forward kinematics vs `robot_dh.m`

**Electronics (`02_Electronics`, specification level)**
- [ ] Motor, gearbox, driver and encoder selection per joint, with datasheets
- [ ] Wiring/block diagram, power budget, BOM and cost (the proposal's budget section needs it)

**Documentation / project**
- [ ] Proposal text (`04_Docs` is still the template): problem, objectives, literature, method, timeline, budget, references
- [ ] Figures and videos in `05_Media`, deliverables in `06_Releases`
- [x] Version control (git, with Git LFS for SolidWorks/STEP/Simulink/Word files)
- [ ] Remote backup (e.g. a private GitHub repository)
