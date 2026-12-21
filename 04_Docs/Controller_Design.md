# Joint controller design: how it was built and why

This note walks through the controller for the 6-DOF arm from first principles. It doubles as the outline
for the report sections on dynamics, actuators and control. All files mentioned are in
`03_Software/matlab_sim/`; run them from that folder.

## 0. The big picture

A controller is a loop that runs 1000 times per second:

1. **Measure** where each joint is (encoder).
2. **Compare** with where it should be right now (the reference trajectory).
3. **Decide** how much torque each motor must produce to remove the difference.
4. **Apply** that torque; the arm moves; repeat.

Step 3 is the "control law". To design it properly you first need two models:

- a **plant model**: how the arm responds to torque (masses, gravity, inertia);
- an **actuator model**: what the motors can physically deliver (torque limits, gear ratio, friction,
  sensor resolution).

That gives the order of work: dynamics → actuators → closed-loop model → control laws → comparison.

```
reference q_d(t) ──►  CONTROLLER  ──u──►  ACTUATORS  ──τ──►  ARM (Simscape)
                         ▲          (stepper + gearbox                │
                         │           + friction)                      │ q
                         └──────────── ENCODERS ◄─────────────────────┘
```

## 1. Dynamic model (how much torque does the arm need?)

The kinematics (`robot_dh.m`) say *where* the arm is. Dynamics say *what torque* is needed to move it.
For any robot arm the joint torques obey

    τ = M(q)·q̈ + C(q, q̇)·q̇ + g(q)

| term | meaning | felt when |
|---|---|---|
| `M(q)·q̈` | inertia: torque to accelerate the links. `M` changes with the pose (an outstretched arm is harder to swing) | speeding up / slowing down |
| `C(q,q̇)·q̇` | Coriolis and centrifugal effects: moving joints push on each other | moving fast |
| `g(q)` | gravity: torque just to hold the arm still | always |

- `robot_dyn.m` gives every DH link the mass, centre of mass and inertia of its CAD part
  (from `Assem1_DataFile.m`).
- `rne_dh.m` computes `τ` with the recursive Newton–Euler algorithm, the standard efficient method. It is
  plain MATLAB (no toolbox), so the same code can run inside Simulink or later on a microcontroller.
- **Check:** `verify_dynamics.m` moves the Simscape model and compares the torque Simscape needs with our
  model: they agree to about 1e-12 N·m (a relative error of 1e-14). It also checks `rne_dh` against the Robotics Toolbox. Prints PASS.

> The CAD has no materials assigned, so SolidWorks computes every part at 1000 kg/m³ (7.95 kg in total).
> To get realistic loads, `scale_smidata_mass.m` scales all masses and inertias by one factor (6.29) so
> the arm weighs 50 kg, like the NEURA MAiRA it is based on (48–53 kg). That is 18.6 kg of moving
> links. The size of the loads is now realistic; how the mass is spread along the arm is still a
> placeholder until real materials and the motors are in the CAD.

## 2. Actuator model (what can the motors do?)

Chosen concept: **hybrid stepper + planetary gearbox + 14-bit magnetic encoder on the motor shaft**, with a
closed-loop (field-oriented) driver. That driver lets the controller command *torque*, like a servo, and
the motor cannot lose steps; it can only run out of torque. Data are in `actuator_params.m`
(generic NEMA 34 for J1/J3, NEMA 42 for J2, NEMA 17 for J4–J6; replace them with datasheet values once
parts are chosen).

What the model includes, and why each matters:

| effect | model | why it matters |
|---|---|---|
| Stepper torque falls with speed | pull-out curve, `motor_torque_limit.m` | a fast move can ask for torque the motor doesn't have |
| Gearbox | joint torque = G·η·motor torque | G = 10–15 multiplies torque but divides speed |
| Rotor inertia | `Jr = Jm·G²` added at the joint | the rotor spins G times faster, so it counts G² times; on the wrist joints it is **larger than the link itself** |
| Friction | viscous `B·q̇` + Coulomb `Tc` | needs extra torque, causes steady-state error without integral action |
| Encoder | angle rounded to 2π/(2¹⁴·G) | the controller never sees the true angle |
| Digital controller | 1 kHz, one-sample delay | real hardware computes, then applies |

**Sizing:** `size_actuators.m` checks the worst gravity torque (with a 0.5 kg design payload) and the torque
needed along the test trajectories against what each motor can give at that speed. Output:
`05_Media/controller/actuator_sizing.png`. It also checks whether each joint can run at the MAiRA's
maximum joint speed while holding its worst gravity torque.

At the 50 kg mass the first NEMA 23 drives were too weak (the shoulder needs about 101 N·m to hold the arm
out and had 68 N·m). The drives were resized by searching motor × gear ratio against these criteria:

| joint | motor | G | static load | waypoints | fast | holds worst gravity up to |
|---|---|---|---|---|---|---|
| J1 base yaw | NEMA 34, 8.5 N·m | 15 | 0.00 | 0.05 | 0.56 | 687 °/s (MAiRA 120) |
| J2 shoulder | NEMA 42, 20 N·m | 15 | 0.47 | 0.30 | 0.75 | **88 °/s (MAiRA 120)** |
| J3 elbow | NEMA 34, 8.5 N·m | 15 | 0.36 | 0.36 | 0.68 | 178 °/s (MAiRA 150) |
| J4–J6 | NEMA 17, 0.45 N·m | 10 | ≤ 0.42 | ≤ 0.37 | ≤ 0.59 | ≥ 400 °/s (MAiRA 200–360) |

Load = needed torque / available torque. Every joint keeps at least 20 % margin. The one gap is speed at
the shoulder. Holding the stretched-out arm at 120 °/s takes about 300 W of motor power, more than a
stepper delivers, so it is a reason to consider a servo motor (as MAiRA uses) for J2.

## 3. Closed-loop simulation model

`build_arm_control.m` generates `arm_control.slx` from the CAD model `Assem1.slx` (which stays unchanged):

- joints switched from "move along this path" (motion input) to "here is a torque" (torque input), so the
  arm now really falls if the controller does nothing;
- per joint, the actuator is built as a small Simscape rotational network: torque source → rotor inertia
  + friction → joint (via the *Rotational Multibody Interface*). The torque limit is a lookup table on
  the joint speed;
- each joint has hard stops at its range of motion (`cfg.qlim` in `robot_dh.m`, taken from the NEURA MAiRA
  datasheet): a stiff spring-damper that only acts if the joint runs past the limit;
- the controller is a MATLAB Function block running `joint_controller.m` every 1 ms.

`simulate_controller(ctrlType, trajName)` runs one case and returns errors and torques.

## 4. Control laws

Both controllers share the same front end (encoder rounding, velocity estimated by differencing the
encoder and filtering at 100 Hz) and the same back end (convert joint torque to motor torque, limit to the
driver current, freeze the integral when saturated = *anti-windup*). They differ in the middle.

### 4a. PID with gravity compensation (independent joint control)

    τ = Kp·e + Kd·ė + Ki·∫e dt + g(q)          e = q_d − q

- `Kp·e`: push back proportionally to the error (a spring).
- `Kd·ė`: resist fast error changes (a damper), which prevents overshoot.
- `Ki·∫e`: slowly build up torque against any constant error (friction, model errors).
- `g(q)`: cancel gravity using the model, so the PID only has to deal with motion.

Each joint is treated separately as if it were a constant inertia `J`. In reality `J` changes with the pose
and the joints disturb each other; the PID has to fight that as if it were noise.

### 4b. Computed-torque control (model-based)

    v = q̈_d + Kd·ė + Kp·e + Ki·∫e dt
    τ = M(q)·v + C(q,q̇)·q̇ + g(q) + friction(q̇_d)

The model *cancels* the arm's physics: inertia, coupling, gravity and friction. What remains is six
independent, identical, simple systems `ë + Kd·ė + Kp·e + Ki·∫e = 0`. It is more accurate when moving
fast, but it depends on the model being right.

### 4c. Tuning rule (pole placement)

The target is that each joint error decays like three equal poles at `s = −ω`, i.e. critically damped,
no overshoot:

| | Kp | Kd | Ki |
|---|---|---|---|
| PID (per joint) | 3·Jmin·ω² | 3·Jmin·ω | min(Jmin·ω³, ½·Kp·Kd/Jmax) |
| Computed torque | 3ω² | 3ω | ω³ |

with ω = 2π·4 Hz.

Why the PID row looks different: the PID sees each joint as one inertia `J`, but `J` depends on the pose.
The base joint J1 is the extreme case: about 60 times more inertia with the arm stretched out than with it
upright. One fixed set of gains has to be stable over the whole range `[Jmin, Jmax]`:

- Kp and Kd are tuned for `Jmin`, so the joint is exactly on target there and slower (but still stable) at
  larger inertia.
- Ki is capped. A third-order loop `J·s³ + Kd·s² + Kp·s + Ki` is only stable if `Kp·Kd > J·Ki` (Routh
  criterion), so the cap keeps it stable up to `Jmax` with a factor-2 margin.

So the PID is as fast as computed torque only at its smallest inertia. That is exactly the weakness the
comparison shows. Computed torque has no such problem because it multiplies by the true `M(q)` at every
pose. The bandwidth is limited by the 1 kHz loop and the 100 Hz velocity filter (stay a factor
of ~10 below it). `control_params.m` holds all of this; change `bandwidthHz` to try other values.

## 5. Results

Produced by `compare_controllers.m` (table in `05_Media/controller/controller_comparison.csv`, plots next to it).

Arm at 50 kg, drives as in section 2, bandwidth 4 Hz. The gripper (0.3 kg, section 7) is on the flange and
the controller knows its mass; no extra payload.

| trajectory | controller | joint error RMS / max (deg) | tool error RMS / max (mm) | peak torque use | saturated |
|---|---|---|---|---|---|
| hold | PID | 0.0012 / 0.011 | 0.05 / 0.26 | 36 % | 0 % |
| hold | CTC | 0.0017 / 0.008 | 0.01 / 0.11 | 37 % | 0 % |
| waypoints | PID | 0.70 / 3.3 | 19.7 / 42.2 | 36 % | 0 % |
| waypoints | CTC | 0.013 / 0.11 | 0.03 / 0.09 | 37 % | 0 % |
| fast | PID | 37 / 203 | 678 / 2071 | 100 % | 26 % |
| fast | CTC | 0.023 / 0.21 | 0.14 / 0.35 | 57 % | 0 % |

- **Holding still:** both are excellent. Gravity compensation does almost all the work, and the error is
  close to the encoder resolution.
- **Moderate motion (waypoints):** computed torque is about 450 times more accurate at the tool
  (0.09 mm vs 42 mm). The PID only produces torque once an error exists, and its gains are tuned for the
  smallest inertia, so it lags wherever the arm is heavier.
- **Fast motion:** the PID fails. Its error grows until the motors saturate (26 % of the time), and it
  loses the trajectory completely (203° joint error). Computed torque supplies the inertia and coupling
  torque in advance from the model, stays under 0.4 mm and uses only 57 % of the available torque.
- The same drives make the difference: the choice of controller decides whether this arm can move fast.
  Computed torque relies on the model being right, which is the robustness test listed below.
- **Where the PID fails** (`joint_error_fast.png`): at J1, the base. With the arm stretched out, J1's
  inertia is about 50 times the `Jmin` its gains were tuned for, so its loop is far slower than designed.
  It falls behind, overshoots by about 200°, and that throws the shoulder and elbow off their paths.
  `motor_torque_fast.png` shows both controllers using almost the same torque until the PID starts to
  lag (t ≈ 2.5 s). So the drives are large enough: this is a control problem, not a motor problem.
- **Fairness note:** the PID gains are chosen to be stable at *every* pose (section 4c). Tuning J1 for a
  typical pose tracks better (an earlier run with lighter placeholder masses gave a 14° maximum on
  "fast"), but then the loop is ~8 times stiffer than designed with the arm upright, close to the limit set
  by the 1 kHz loop and the velocity filter. A fixed-gain PID has to pick one; a *gain-scheduled* PID
  (gains scaled by the current inertia) would close much of the gap, and that is half of what computed
  torque does anyway.

### 5b. Robustness: what if the model is wrong?

Both controllers lean on the model: PID for gravity, computed torque for everything. On the real arm the
link masses are CAD estimates, and the controller doesn't know what the gripper is holding.
`robustness_test.m` keeps the simulated arm as the truth and gives the controller wrong beliefs:

| case | what the controller believes |
|---|---|
| exact | the truth (reference) |
| mass −20 % / +20 % | every link 20 % lighter / heavier than it is |
| payload | only the gripper, but an extra 0.5 kg sits 50 mm past the flange |
| mass −20 % + payload | both: the arm is heavier than believed everywhere |

The payload is a point mass added to the simulated arm (`build_arm_control`, section 2b). Check: when
the controller is told about it, tracking is as good as without payload (0.107 vs 0.110 mm), and the
extra holding torque at J2/J3 matches the model to three digits.

Worst tool error (mm). Full table: `05_Media/controller/robustness.csv`; plots: `robustness_summary.png`,
`robustness_tool_error.png`.

| run | exact | mass −20 % | mass +20 % | payload | −20 % + payload |
|---|---|---|---|---|---|
| PID / hold | 0.26 | 7.7 | 5.2 | 5.4 | 14.8 |
| CTC / hold | 0.11 | 1.0 | 0.68 | 1.2 | 2.3 |
| PID / waypoints | 42 | 46 | 41 | 52 | 63 |
| CTC / waypoints | 0.09 | 1.0 | 0.70 | 0.85 | 2.0 |
| CTC / fast | 0.35 | 0.51 | 0.80 | 0.93 | 1.5 |

Computed torque never saturated a motor (peak torque use ≤ 82 %). The PID did once: on waypoints with
−20 % + payload it reached 98 % and was at the limit 2 % of the time.

**What the numbers say**

- **Computed torque degrades gracefully.** A 20 % mass error costs about 1 mm; the worst combination costs
  about 2 mm. Even then it is about 20 times better than PID *with a perfect model* on every moving
  trajectory (2.0 mm vs 42 mm on waypoints).
- **When the model is wrong, most of the error is at the start of a hold** (`robustness_tool_error.png`):
  at t = 0 the gravity compensation is off, so the arm sags until the integral term has built up the
  missing torque. Computed torque recovers in about 0.3 s, the softer PID in about 2 s, oscillating as it
  does. Once settled, both are back below 0.1 mm. That is what the integral term is for.
- **An unknown payload shows almost entirely at the wrist bend J5** (1.4° there). The reason is the
  feedback stiffness. With pole placement the restoring torque per radian is `Kp·M`, and the wrist's
  inertia `M` is small. For J5 with the gripper on: 3·(2π·4)²·0.011 ≈ 21 N·m/rad, while the payload adds
  0.5 kg · 9.81 · 0.1 m ≈ 0.5 N·m. So 0.024 rad ≈ 1.4° of sag before the integral catches up. The big
  joints have the opposite situation: large `M`, so a large stiffness.
- **The gripper made the arm more robust to an unknown payload.** Without a tool (an earlier run of this
  test) J5's inertia was 0.005 kg·m², half the stiffness, and the same payload cost 2.8 mm instead of
  1.2 mm. A heavier wrist is stiffer under this tuning rule.
- **Model errors matter less to the PID when moving**: most of its 42 mm error comes from lagging at J1
  (section 5), which a better gravity model does not fix.

**What a real robot does about it:** the operator enters the tool and payload mass (every industrial arm
has a "payload" setting), so the model knows it. The `payload` vs `exact` difference here is the price of
forgetting to. A further step is to estimate the payload automatically from the holding torques.

## 6. Limitations and next steps

- Masses are scaled to the reference weight, not from real materials; motors and gearboxes are not in the
  CAD either. Redo
  `size_actuators`, `compare_controllers` and `robustness_test` after the CAD update.
- Robustness was tested for link-mass errors and an unknown payload (section 5b). Not tested: wrong
  friction, wrong centre-of-mass positions, wrong rotor inertia.
- Not modelled: gearbox backlash and elasticity, motor electrical dynamics (current loop),
  encoder homing.
- Tasks (section 7): the gripper, cube and blocks exist only in the simulation; gripping is a spring law,
  not finger friction, so a grip can't fail by slipping. Objects touch the table and each other (stacking)
  but not the fingers or the arm. There is no collision checking: the task paths are kept clear by
  choosing them (vertical approach, 15 cm lift, a travel height above the tallest stack). The spray model ignores paint flow and
  drying.
- Cartesian (task-space) control is not needed: trajectories are planned in Cartesian space and converted
  with IK (`ik_robust.m`), then tracked in joint space.

## 7. Doing actual work: pick-and-place, spray painting, Tower of Hanoi

Sections 1–6 built a controller that makes each joint follow a reference angle. To do *work* the robot
needs one more layer on top: something that turns "pick up that cube" into those reference angles. This
is the **task layer**. The joint controller underneath does not change.

```
task (list of tool moves) ──► plan_task ──► joint reference q, q̇, q̈ ──► joint controller ──► arm
   "go above A, down, close,      straight lines,                       (section 4, 1 kHz)
    up, across to B, ..."         IK, smooth spline        + gripper command ─────────┘
```

### 7a. The work cell and the tool (`workcell.m`)

The CAD has no end effector yet, so the tool exists **only in the simulation** (`build_arm_control`,
section 2c):

- **Tool:** a simple parallel two-finger gripper on the flange, 0.3 kg. The fingers slide open and closed;
  a small airbrush nozzle sits in the middle of the palm, pointing along the tool axis. One tool does both
  jobs: fingers for gripping, nozzle for painting.
- **Table** in front of the arm, top 0.20 m above the floor. On it: a 50 mm, 0.2 kg cube at spot A, and a
  400 × 500 mm canvas. Tool + cube = 0.5 kg, exactly the design payload the motors were sized for.

**How gripping is simulated.** Real fingers hold an object by friction. Simulating finger contact exactly
is slow and fragile, so the standard simplification is used: while the gripper is closed, a stiff
spring-damper pulls the cube to the grasp point between the fingers (`tool_object_forces.m`). The arm gets
the equal and opposite force, so it really feels the cube's weight and inertia. The table holds the cube
up with a contact spring. The cube is a free body: if the grip or the placing were wrong, it would visibly
end up in the wrong place.

**The controller knows what it holds.** Like a real robot's "payload" setting, the controller's model
includes the tool at all times and adds the cube while the gripper is closed (`joint_controller` blends the
two models with the gripper command).

### 7b. From tool moves to joint angles (`plan_task.m`)

A task is a short list of steps, each a tool pose `[x y z yaw]` with the tool pointing down:

| step type | what the tool does | used for |
|---|---|---|
| `joint` | moves smoothly in joint space (the path is a curve) | long moves in free space: fast and far from limits |
| `line` | moves along a straight line | approaching, lifting, painting strokes |
| `wait` | stands still | closing and opening the gripper |

Straight lines need inverse kinematics at every point. `plan_task` samples the path at 100 Hz and solves
each sample with a few Newton steps, starting from the previous solution so the arm keeps the same posture.
A smooth spline through those samples gives the joint angles, speeds and accelerations at 1 kHz. Computed
torque needs the accelerations as feedforward, so they must be smooth. The planner also checks the joint
limits, the elbow fold and the distance to the wrist singularity.

### 7c. The two tasks

**Pick-and-place** (`task_pick_place.m`, 12.3 s): from the ready pose to 15 cm above the cube, straight
down, close the fingers, straight up, straight across to above B while turning 90°, straight down until the
cube sits on the table, open, straight up, back to ready. The vertical approach and retreat keep the fingers
clear of the cube.

**Spray painting** (`task_paint.m`, 66 s): the classic back-and-forth ("lawnmower") pattern. The nozzle is
15 cm above the canvas and the spray spot is about 8 cm across. Strokes run sideways, 3 cm apart, so
neighbouring stripes overlap and add up to an even coat. Each stroke speeds up off the canvas, crosses it at
a constant 0.25 m/s with the airbrush on, then slows down off the canvas again. Constant speed is the whole
point: the paint laid down per metre equals flow divided by speed, so slowing down leaves a thick stripe and
speeding up leaves a thin one.

**Paint model** (`spray_deposit.m`): wherever the nozzle axis meets the canvas, paint lands in a round
Gaussian spot that widens with distance. Adding that up along the nozzle's *real* motion gives a thickness
map. The flow is set so the *planned* path gives 50 µm. Any tracking error then shows directly as thick,
thin or bare patches.

### 7d. Results

Produced by `run_tasks.m` (table: `05_Media/tasks/task_results.csv`; plots: `pick_place.png`,
`paint_thickness.png`, `paint_path.png`). Same controllers, gains and bandwidth (4 Hz) as section 5.

**Pick-and-place**

| | PID | computed torque |
|---|---|---|
| max tool tracking error | 16 mm | 0.10 mm |
| cube's final position error at B | 0.12 mm | 0.08 mm |
| cube's final angle error (target 90°) | 0.05° | 0.06° |
| cube slip in the fingers while held | 0.10 mm | 0.10 mm |
| peak torque use / saturated | 36 % / 0 % | 36 % / 0 % |

Both controllers deliver the cube. The moves are slow (peak joint speed 69 °/s), and the arm stands
still at the pick and the place while the fingers close and open. The PID's 16 mm lag on the way has
settled by then, so it doesn't show in where the cube ends up. The 0.1 mm "slip" is simply the grip spring
stretching under the cube's weight (0.2 kg · 9.81 / 2·10⁴ N/m).

**Spray painting** (target: 50 µm everywhere on the canvas)

| | PID | computed torque | planned path (perfect arm) |
|---|---|---|---|
| max tool tracking error | 42 mm | 0.11 mm | 0 |
| unevenness (std / mean on the canvas) | 24 % | 0.38 % | 0.32 % |
| thinnest spot (% of target) | 56 % | 97 % | 97 % |
| canvas with ≥ 90 % of the target | 53 % | 100 % | 100 % |
| overspray (paint that missed the canvas) | 34 % | 32 % | 32 % |
| peak torque use / saturated | 43 % / 0 % | 42 % / 0 % | – |

Painting is where the controller matters. The nozzle must keep a constant speed on every stroke, and the
stroke reverses every 2 s. The PID lags at each reversal (mostly at the base, J1, as in section 5), so the
nozzle crosses some parts of the canvas slowly (thick, yellow blobs in `paint_thickness.png`) and others
fast (thin, blue). Half the canvas gets less than 90 % of the paint it should. Computed torque follows the
path to 0.1 mm, and its paint layer is practically the same as the perfect arm's. The 32 % overspray is
by design: the strokes run past the canvas edges so the edges get a full coat.

**Conclusion.** For point-to-point work like pick-and-place, where accuracy only counts at the stops, a
well-tuned PID is enough. For path work like painting, gluing or welding, where accuracy counts *along*
the path, the model-based controller is required.

### 7e. Tower of Hanoi: many moves, three objects, stacking

The third task is the classic puzzle (`task_hanoi.m`, `run_hanoi.m`). Three wooden blocks (80, 65 and
50 mm wide, 40 mm high, 0.20 / 0.13 / 0.08 kg) start stacked on spot A, the largest at the bottom. The arm
has to move the whole stack to spot C, one block at a time, never putting a block on a smaller one;
spot B is the spare.

**Step 1: solve the puzzle (the "what").** The recursive solution is short:

```
to move the top m blocks from X to Z, using Y as the spare:
    move the top m-1 blocks from X to Y   (using Z)
    move block m from X to Z
    move the m-1 blocks from Y to Z       (using X)
```

For three blocks that gives 2³ − 1 = 7 moves: 3:A→C, 2:A→B, 3:C→B, 1:A→C, 3:B→A, 2:B→C, 3:A→C
(block 1 is the largest). `task_hanoi` writes out this list, then keeps a record of what is on each spot,
so every move knows how high its block sits now and how high it must be put down. It also checks the rule
on every move and stops with an error if it would be broken.

**Step 2: turn each move into tool moves (the "how").** Each move is the pick-and-place of section 7c
with heights taken from the stacks: across at the travel height, straight down to the top block, close,
straight up, across, straight down until the block sits on the stack, open, straight up. The fingers hold
each block 10 mm above its centre. The travel height keeps the fingertips 4 cm above a full tower, so the
straight lines never cross a stack. In total: 7 moves, 56 s, peak joint speed 81 °/s.

**Step 3: what changes in the simulation.**

- *Several free objects.* `build_arm_control(3)` generates `arm_control_3obj.slx` with three free blocks
  instead of one cube. `tool_object_forces` gives each block table contact, and now also **block-on-block
  contact**: where one block's footprint overlaps another's and it sinks into the top of it, a spring
  pushes them apart (equal and opposite, so the lower block really carries the upper one). A misplaced
  block would slide off or tilt.
- *Which block the fingers hold.* The plan says which block each grip is for; the grip spring acts on that
  block only.
- *The controller knows what it holds.* Section 7a's payload blend is now scaled by the held block's mass:
  `load = grip · m_block / m_cube`. This is exact, not an approximation, because the torque a payload needs
  is linear in its mass (RNE: τ = τ(tool) + m·(stuff that depends only on q, q̇, q̈ and where the mass sits)).

**Results** (`run_hanoi.m`; table `05_Media/tasks/hanoi_results.csv`, plot `hanoi.png`; same gains and
4 Hz bandwidth as before):

| | PID | computed torque |
|---|---|---|
| tower solved (every block within 5 mm of its place on C) | yes | yes |
| worst block's final position error | 0.94 mm | 0.23 mm |
| max tool tracking error | 11.7 mm | 0.11 mm |
| worst slip of a block in the fingers while held | 0.50 mm | 0.11 mm |
| peak torque use / saturated | 36 % / 0 % | 36 % / 0 % |

Both controllers solve the puzzle. Like pick-and-place it is point-to-point work: accuracy only counts
where a block is set down, and the arm waits there while the fingers open. The PID's 12 mm lag on the
way has mostly settled by then, but not quite: it lets go while the tool is still 0.3–0.9 mm off, which is
why its blocks end up a little further from their places. Computed torque has settled when it lets go.
With 7 moves, every block set down is a chance for a small error to add up on the stack; the results show
it doesn't: each block lands within a millimetre, far inside the 5 mm the stack can tolerate.

**The same task in Gazebo (ROS 2).** `export_ros_task.m` writes the planned joint path and the blocks to
`eduarm_bringup`; `hanoi_task.py` plays it through ros2_control in Gazebo, closes the fingers and fixes the
block to the hand while it is carried (see README, "Tower of Hanoi in Gazebo"). Gazebo's joints are
position-controlled, so this checks the plan and the gripping logic on a second physics engine, not the
MATLAB controllers. Result: solved, every block within 1.4 mm of its place.
