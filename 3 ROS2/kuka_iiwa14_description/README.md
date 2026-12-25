# kuka_iiwa14_description

ROS 2 package for the KUKA LBR iiwa 14 R820 — robot description, visualisation,
closed-loop Cartesian control, and every motion-control law of the course
slides at torque level on the full coupled dynamics.

Generated from our own SolidWorks assembly by way of its Simscape Multibody
model (`make_urdf2.m`), so the CAD, the D-H table, the dynamic model, the three
MATLAB controllers and this description all come from one source and cannot
disagree with each other.

Introduction to Robotics (EMEg5107) — AASTU, Section B.

---

## Quick start

Everything below runs from **Windows cmd**; `wsl ... --` hands the command to
Ubuntu, so there is no window to switch.

Build (15–30 s, returns to the prompt):

```
wsl -d Ubuntu-22.04 -- bash "/mnt/c/Users/HP/OneDrive/Desktop/Classes/AASTU/5th 1st/robotics/Introduction to Robotics 2026/Assigment/KUKA ROBOT 2024/ROS2/finish_ros2.sh"
```

Stop everything (3 s, returns to the prompt) — **run this between launches**:

```
wsl -d Ubuntu-22.04 -- bash "/mnt/c/Users/HP/OneDrive/Desktop/Classes/AASTU/5th 1st/robotics/Introduction to Robotics 2026/Assigment/KUKA ROBOT 2024/ROS2/stop_ros2.sh"
```

Anything with `ros2 launch` in it runs until stopped and occupies that window.
Use a second cmd window for the stop command.

---

## The demonstrations

### 1 · Drive it by hand

```
wsl -d Ubuntu-22.04 -- bash -lc "source ~/ros2_ws/install/setup.bash && ros2 launch kuka_iiwa14_description display.launch.py"
```

RViz plus one slider per joint. `robot_state_publisher` turns the slider values
into the TF tree; RViz draws the meshes.

Worth trying: Joint2, Joint4 and Joint6 are the **pitch** joints and swing the
arm. Joint1, 3, 5 and 7 are the **roll** joints and twist about the arm's own
axis, barely moving the tool. Move Joint1 and Joint3 in opposite directions and
the elbow swings while the hand stays put — that is the null-space motion
`results_ik.txt` found numerically.

### 2 · Automatic sweep

```
wsl -d Ubuntu-22.04 -- bash -lc "source ~/ros2_ws/install/setup.bash && ros2 launch kuka_iiwa14_description demo.launch.py"
```

No sliders. `joint_sweep.py` publishes `/joint_states` directly, driving all
seven joints through the quintic blend `10u³ − 15u⁴ + 6u⁵` — the same profile
as the MATLAB trajectory scripts.

### 3 · Closed-loop Cartesian control

```
wsl -d Ubuntu-22.04 -- bash -lc "source ~/ros2_ws/install/setup.bash && ros2 launch kuka_iiwa14_description closed_loop.launch.py"
```

Two nodes with the loop closed over DDS:

```
iiwa_controller  --/joint_command-->  iiwa_plant
       ^                                   |
       +---------/joint_states-------------+
```

The controller reads the measured angles off the topic at 50 Hz, works out
where the tool should be, solves inverse kinematics, and publishes the result
back. The plant integrates seven joints at 200 Hz and publishes what it
measures. Nothing passes in memory.

The tool traces a pentagram of 80 mm radius, stroke order 1-3-5-2-4-1, each
stroke starting and ending at rest because a corner is a direction reversal.

Options:

```
closed_loop.launch.py feedforward:=false   # see the servo lag
closed_loop.launch.py path:=line           # straight segment instead
closed_loop.launch.py radius:=0.05         # smaller star
closed_loop.launch.py stroke_time:=4.0     # slower
```

**The experiment**: the plant is critically damped at the bandwidths in
`gains.mat`, so a joint tracking a ramp of rate *v* lags by 2*v*/ωₙ.
Commanding that term in advance cancels it.

| | max | mean |
|---|---|---|
| `feedforward:=false` | 36.86 mm | **15.42 mm** |
| default (on) | 18.18 mm | **4.02 mm** |

3.8× in the mean, and the corners visibly round off without it. Full write-up
in `results_ros2_closed_loop.txt`.

---

## Checking it from a second window

```
wsl -d Ubuntu-22.04 -- bash -lc "source ~/ros2_ws/install/setup.bash && ros2 topic list"
wsl -d Ubuntu-22.04 -- bash -lc "source ~/ros2_ws/install/setup.bash && ros2 topic hz /joint_states"
wsl -d Ubuntu-22.04 -- bash -lc "source ~/ros2_ws/install/setup.bash && ros2 node list"
```

`ros2 topic hz /joint_states` should report about 50 Hz. That is the proof the
messages are really flowing rather than the arm being animated locally.

---

## What is in the package

| Path | Contents |
|---|---|
| `urdf/kuka_iiwa14.urdf` | 9 links, 7 revolute joints + 1 fixed (the welder) |
| `meshes/*.stl` | 9 visual meshes from SolidWorks, in mm, scaled 0.001 |
| `scripts/iiwa_kinematics.py` | FK, geometric Jacobian and damped least squares IK, parsed from the URDF |
| `scripts/iiwa_plant.py` | the seven joints as closed servos |
| `scripts/iiwa_controller.py` | Cartesian trajectory + IK, closes the loop |
| `scripts/iiwa_mujoco_plant.py` | the arm in MuJoCo (CAD model); joint servo inside, or torque mode |
| `scripts/iiwa_torque_controller.py` | torque controller node, nine laws (`law:=`) |
| `scripts/iiwa_control_laws.py` | the laws and the reference generator, no ROS imports |
| `scripts/iiwa_dynamics.py` | M(q), C(q,q̇)q̇, g(q), J, J̇q̇ from the URDF (Newton–Euler) |
| `mujoco/iiwa_cad.xml` | the MuJoCo plant model, from the CAD export |
| `scripts/joint_sweep.py` | the open-loop sweep for `demo.launch.py` |
| `launch/` | `display`, `demo`, `closed_loop`, `mujoco_loop`, `torque_loop` |
| `rviz/view.rviz` | Fixed Frame already set to `Base` |

Link masses, centres of mass and full inertia tensors come from the CAD.
Inertias are rotated into each link frame with a parallel-axis correction and
checked for positive definiteness. Joint effort limits are the published
iiwa 14 values — 320, 320, 176, 176, 110, 40, 40 N·m, the same `tau_max` the
MATLAB controllers use. Position limits are ±170, ±120, ±170, ±120, ±170,
±120, ±175 degrees.

---

## Notes

- **The two zero poses.** With all sliders at 0.00 the arm is bent, while the
  D-H table at q = 0 gives it straight up, 1306 mm tall. Both are correct. The
  URDF's zero is the CAD assembly pose, which Simscape treats as its joint
  zero; the D-H zero is the straight-up pose of the analytical model. The two
  are related by the per-joint sign flips and base rotation that
  `kinematics_report.m` solves for by search.

- **A broken-looking robot in RViz** — links floating apart — means the nodes
  have stopped and the TF tree has gone stale, not that the model is wrong.
  Close RViz, run the stop script, launch again.

- **Zombie processes.** If the stop script reports survivors that will not die,
  they are zombies: already dead, waiting for a parent that is gone. They hold
  nothing. `wsl --shutdown` from Windows cmd clears them in about 5 seconds.

- The meshes are visual only. No `<collision>` geometry is defined, so this
  package is for visualisation, kinematics and control — not collision-aware
  planning.

- `robot_state_publisher` publishes `/robot_description` as a latched topic,
  which is what the RobotModel display subscribes to in `view.rviz`. Loading
  RViz without that config means setting the Fixed Frame to `Base` yourself,
  or the robot will not appear.

---

## Building from scratch on another machine

`setup_ros2.sh` installs ROS 2 Humble on a fresh Ubuntu 22.04 (WSL or
otherwise) and then builds this package. About 1 GB of download for the lean
set; `./setup_ros2.sh full` pulls `ros-humble-desktop` at roughly 3 GB.

## Update (4 December 2026): the loop on the full coupled dynamics

`iiwa_mujoco_plant.py` replaces the ideal plant with the real coupled arm in MuJoCo (model in `mujoco/iiwa_cad.xml`, built from the CAD export).

```
pip install mujoco
ros2 launch kuka_iiwa14_description mujoco_loop.launch.py
ros2 launch kuka_iiwa14_description mujoco_loop.launch.py servo:=ijc feedforward:=true
```

Predicted mean star error: 1.9 mm (computed-torque servo, feedforward off, the default).

**Joint convention:** this package uses the D-H convention. The MATLAB/CAD model turns joints A3–A7 the other way: `q_CAD = diag(1,1,-1,-1,-1,-1,-1) q_URDF`.

**Inertial data:** the URDF's `<inertial>` blocks were rewritten from the CAD export on 4 December; before that every centre of mass lay outside its link.

## Update (5 December 2026): every control law of the slides, at torque level

Course slides *Control of Motion* (Control.pdf), all methods, one node:

```
ros2 launch kuka_iiwa14_description torque_loop.launch.py                     # op_id, star
ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=pd path:=hold   # slide 16
ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=id_pid rviz:=false
```

```
iiwa_torque_controller --/joint_effort_command (effort)--> iiwa_plant (MuJoCo, servo:=torque)
          ^                                                     |
          +------------- /joint_states (q, qd) ---- /clock -----+
```

| `law:=` | slides | law | star, mean / max (mm) |
|---|---|---|---|
| `ijc` | 6 | decentralized PID per joint on the IK reference | 3.30 / 8.72 |
| `rmrc` | 7 | decentralized, resolved motion rate Δq = J#(x_d − x) | 3.29 / 8.74 |
| `pd` | 12–16 | u = Kp e + Kd ė | 177.6 / 194.1 |
| `pd_g` | 17–18 | u = g(q) + Kp e + Kd ė | 1.95 / 3.61 |
| `id_pd` | 19–21 | u = M(q̈_d + Kd ė + Kp e) + Cq̇ + g | 0.35 / 0.46 |
| `id_pid` | 19–21 | the same with an integral term | 0.04 / 0.12 |
| `op_pd_g` | 27 | u = g + Jᵀ Kp (x_d − x) − Kd q̇ | 5.87 / 15.03 |
| `op_pd_gx` | 28 | u = g + Jᵀ (Kp (x_d − x) − Kd ẋ) | 1.07 / 1.71 |
| `op_id` | 29–30 | u = M J#(ẍ_d − J̇q̇ + Kd ė + Kp e) + Cq̇ + g | 0.35 / 0.41 |

Measured over ROS 2 Humble, second lap of the star (11 s, 5001 samples).
`run_control_laws.sh` reruns the whole table in about nine minutes.

**Slide 16, measured.** `law:=pd path:=hold`: PD without gravity compensation
settles at q − q_d = −Kp⁻¹ g(q). Measured +7.82° at joint 2 against +7.83°
predicted, and the tool hangs 177 mm low. `law:=pd_g` brings that to 0.4 mm.

**How it is built.**
- The controller knows only the URDF. `iiwa_dynamics.py` computes M, Cq̇ and g
  by Newton–Euler from the URDF's inertial data. Against the CAD plant: M within
  0.66 %, g within 0.98 %, so every law runs with a real, small model error.
- The 7-joint arm has a 6-D task, so J is 6×7. J⁻¹ on the slides becomes the
  pseudo-inverse J#, and the spare joint (the elbow) gets a posture term in the
  null space (slide 26). For the torque-level laws it is the dynamically
  consistent projector I − JᵀΛJM⁻¹, which cannot push the tool.
- Operational-space PD gains: Kp = ωx² Λ₀, Kd = 2ωx Λ₀, with Λ₀ the task-space
  inertia at home, ωx = 2π·2 rad/s. About the tool axis the task inertia is
  5×10⁻⁴ kg·m², 20 000 times smaller than along the path, so a diagonal gain
  rings there.
- **Lock-step.** The plant steps only when the torque answering its last state
  has arrived (the controller echoes the stamp), then publishes the new state
  and `/clock`. The delay is exactly one 2 ms step on any computer. Without
  this, an occasional two-step delay made the fixed-gain laws ring at about
  30 Hz (rms torque 18 → 112 N·m); the inverse-dynamics laws did not care.
- If the controller stops answering, the plant waits 0.25 s, then holds the arm
  itself (PD + gravity on the last pose) and warns.
