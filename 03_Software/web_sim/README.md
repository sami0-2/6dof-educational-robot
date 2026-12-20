# EduArm web simulator

An interactive 3D kinematics simulator of the arm that runs in the browser. It shows the CAD
meshes and uses the same model as `matlab_sim/robot_dh.m` and the ROS 2 URDF. Plain HTML +
JavaScript modules with three.js; nothing to install or build.

## Run it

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

`check.html` (<http://localhost:8765/web_sim/check.html>) is the self-test. It must print **PASS**.

## What you can do

| Panel | What it shows |
|---|---|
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

The page has no dynamics, controller or collision checking. Those live in the MATLAB
(`arm_control.slx`) and Gazebo simulations.

## Files

```
index.html        the page (panel layout, import map for three.js)
css/style.css
js/kinematics.js  DH model, fkine, closed-form IK, Jacobian. Mirror of robot_dh.m, no three.js
js/urdf.js        reads eduarm.urdf, URDF forward kinematics
js/app.js         3D scene, meshes, gizmo, panels, trajectories
check.html        self-test page (js/check.js): DH vs URDF, IK, manipulability; prints PASS
```

**Keep it in sync**: the meshes are placed by the URDF chain, while every number on the page comes
from the DH table in `kinematics.js`. If `robot_dh.m` changes (geometry or limits), update `DH`, `QLIM`
and `QD_MAX` in `kinematics.js`, regenerate the URDF (`export_urdf`, `verify_urdf`), and reopen
`check.html`: it fails until the two agree.

In the browser console (F12), `eduarm.K` is the kinematics module and `eduarm.state.q` the current
joint angles. Example: `eduarm.K.fkine(eduarm.state.q)`, or `eduarm.setQ([0, 0.5, 1, 0, 0, 0])`.
