# CLAUDE.md

Guidance for Claude Code when working in this repository. See README.md for the project overview and
the roadmap of what is still missing.

## What this is
BSc thesis (AASTU, Electromechanical Eng.): a 6-DOF all-revolute robot arm.
SolidWorks CAD → Simscape Multibody export → MATLAB kinematics (Peter Corke Robotics Toolbox, `SerialLink`)
→ controller design in Simulink, and a ROS 2 simulation. Git repository (branch `main`, no remote yet);
binaries (`*.SLDPRT/SLDASM/STEP/slx/docx`) go through Git LFS (`.gitattributes`). Git for Windows is at
`C:\Program Files\Git\cmd`; shells started before its install need it added to PATH.

## Project decisions (confirmed by the user, 2026-12-16)
- **Size is intentional**: about 1.2 m reach, 1.385 m tall. Don't "fix" it to desktop scale.
- **Scope is simulation**: MATLAB/Simscape **and ROS 2 Jazzy** (installed in the user's WSL). No physical
  build is planned for now.
- **Actuators**: stepper motors + gearboxes + magnetic encoders. Model them that way (torque-speed curve,
  gear ratio, encoder quantisation) when building the controller.
- **Wrist offset**: the user will fix it in SolidWorks. The MATLAB side is already spherical (see the patch below).

## Layout
- `01_Hardware/` – SolidWorks files only (`Assem1.SLDASM` + 7 parts). Binary; do not edit.
- `02_Electronics/`, `05_Media/`, `06_Releases/` – only a README.md each for now (git can't track empty folders).
  `02_Electronics` planned: motor/driver/encoder selection, wiring, power, BOM.
- `03_Software/matlab_sim/` – the ONLY copy of the MATLAB simulation: `Assem1.xml` export, STEP files,
  `Assem1_DataFile.m` (smiData), `Assem1.slx`, and the scripts. Run MATLAB from this folder.
  (Renamed from `03_Firmware_Code/xml/` on 2026-12-19.) A ROS 2 workspace doesn't exist yet. If you create
  one, put it in `03_Software/ros2_ws/` and ask before restructuring `matlab_sim/`.
- `04_Docs/` – `Proposal.docx` (still template text) and `Proposal_Template.docx` (blank department template).
  PDF exports are not kept here; submitted PDFs go to `06_Releases/` as `YYYY-MM-DD_<Deliverable>.pdf`.

## Scripts (`03_Software/matlab_sim/`)
- `robot_dh.m` – DH model + Simscape mapping. `[robot, cfg] = robot_dh()`. Single source of truth.
- `verify_dh.m` – checks DH vs the smiData joint chain AND real Simscape runs. Must print PASS; on FAIL it
  calls `error`, so `matlab -batch "verify_dh"` exits non-zero.
- `ik_robust.m` – multi-start IK, returns the solution nearest the seed. Use it instead of plain `ikine`.
- `tr_rot.m` – `tr_rot('x'|'y'|'z', radians)` 4x4 rotation.
- `circle_down.m`, `test.m`, `run_kinematics.m` – standalone motion demos; each sets `q_traj` and runs `Assem1`.

## Kinematics: rules that must hold
- DH `q = 0` is the CAD pose (arm straight up). Simscape angles are `cfg.toSim(q) = q + cfg.qSimHome`,
  `qSimHome = [-55.5 0 180 0 0 -0.073]` deg. Never feed DH angles straight into `q_traj`.
- Joint order everywhere is J1..J6 = base yaw, shoulder, elbow, forearm roll, wrist bend, flange roll.
  Simscape blocks: Revolute2, Revolute, Revolute1, Revolute5, Revolute4, Revolute3. Demux outputs 1..6 are
  already wired in that order.
- Part names are misleading: `Wrist_yaw` part = J5 wrist bend, `Wrist_pitch` part = J6 flange roll.
- Wrist is spherical in MATLAB (d5 = 0). Use `ik_robust(robot, T, q0)`.
- NEVER use RTB `trotx/troty/trotz/rotx/roty/rotz` here: the Phased Array Toolbox's degree-based `rotx/roty/rotz`
  shadow them, so `trotx(pi)` rotates pi DEGREES with no error. Use `tr_rot`.
- J5's axis points opposite to J2/J3: for a planar pose with q4 = 0, tool pitch = q2 + q3 - q5.
- Elbow fold: q3 = 0 is straight, |q3| near 180 deg is folded; links are in line in the CAD, so warn below ~45 deg.
- In RTB, `Link([theta d a alpha])` ignores theta for revolute joints. Use the `'offset'` option.
- Frames: DH base is Z-up; Simscape World is SolidWorks Y-up (`cfg.T_world_base`). The Transform Sensor
  measures the Wrist_pitch part origin (flange bottom), `cfg.T_tool_sensor` from the tool frame.
- Any future URDF must use the same zero pose, joint axes/directions and frames as `robot_dh.m`.
- After any change to geometry, `robot_dh.m`, or the export, run `verify_dh` and require PASS.

## Wrist-offset patch (temporary, until the CAD is fixed)
- The CAD mounts Wrist_yaw 50 mm sideways. `Assem1_DataFile.m` is patched: `smiData.RigidTransform(10)`
  (`F[Wrist_roll-1:-:Wrist_yaw-1]`) translation z = **+25** mm (exported value −25). That is the only hand edit to
  smiData; change only numbers in that file, never structure.
- Re-export of the FIXED CAD: no patch needed, d5 stays 0, run `verify_dh`.
- Re-export of the UNFIXED CAD: the patch is lost; either re-apply it or set d5 = 0.05 in `robot_dh.m`.

## Simscape model facts (`Assem1.slx`)
- Joints: motion input (from `q_traj` via From Workspace → Demux → Simulink-PS, unit `1` = rad),
  torque computed automatically. Position and velocity sensing are on but unconnected. No limits or damping.
- Gravity [0 -9.80665 0] (Y-up). Model workspace loads `Assem1_DataFile.m` by relative name.
- Mass properties use the default 1000 kg/m³ density (no materials assigned in SolidWorks): placeholders.

## Running MATLAB from the shell
MATLAB R2024b with Simscape Multibody and RTB is installed:
`& "C:\Program Files\MATLAB\R2024b\bin\matlab.exe" -batch "verify_dh"` (run from `03_Software/matlab_sim`).
Startup takes ~1 min; give commands a long timeout. Don't save `Assem1.slx` unless the change is intended.
ROS 2 Jazzy runs in the user's WSL (Gazebo Harmonic is the matching simulator).

## Conventions
- SI units in scripts (m, rad, kg). smiData is in mm and kg·mm² as smimport writes it.
- Keep scripts runnable top-to-bottom with `-batch` (no interactive prompts).
- Script/function layout: H1 help block first (`%NAME  One-line summary.`, usage, `See also`), then
  `clear; clc;` for scripts, then numbered `%%` sections. `checkcode` must report no messages.
- `slprj/` and `*.slxc` are Simulink caches, recreated on every run and git-ignored; never commit them.
