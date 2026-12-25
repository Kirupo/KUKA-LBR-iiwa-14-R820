================================================================================
6 MuJoCo -- independent verification and further experiments
KUKA LBR iiwa 14 R820 | Introduction to Robotics (EMEg5107) | AASTU, Section B
Report: Chapter 10, "Independent Verification and Further Experiments in MuJoCo"
================================================================================

WHAT THIS FOLDER IS
The robot rebuilt in MuJoCo, a second physics engine, directly from the CAD
export (AssemMain_DataFile.m). It matches the Simscape model to 1e-8, replicates
the MATLAB controller study, and runs what MATLAB could not: model error,
friction, an unknown payload, and contact with a work piece.

Everything here runs on Windows, macOS or Linux. No MATLAB, no ROS needed.


--------------------------------------------------------------------------------
INSTALL (once, about 2 minutes)
--------------------------------------------------------------------------------
Windows cmd, in this folder:

    pip install mujoco numpy scipy matplotlib trimesh pillow


--------------------------------------------------------------------------------
WATCH IT (the part to show)
--------------------------------------------------------------------------------
    python view_mujoco.py                          star, computed torque
    python view_mujoco.py --ctrl IJC               star, independent joint PID
    python view_mujoco.py --path line              the 100 mm weld line
    python view_mujoco.py --payload 2              2 kg load the controller doesn't know
    python view_mujoco.py --payload 2 --ctrl CTC_I ... and the integral fix
    python view_mujoco.py --contact                torch touches a plate, stops
    python view_mujoco.py --law op_id              any control law of the course slides:
                                                   ijc rmrc pd pd_g id_pd id_pid
                                                   op_pd_g op_pd_gx op_id

It simulates first (10-40 s), then prints two errors: the error on the task
(while drawing the star, or on the seam) -- the figure the Chapter 10 tables
use -- and the error over the whole run, approach included, which is larger.
Then it opens a 3D window and
replays in real time, looping. Grey line = commanded path, orange = torch tip.
Rotate with the left mouse button, zoom with the wheel.
STOP: close the window, or Ctrl+C in the terminal.

Or just open results/iiwa_star_IJC_vs_CTC.mp4, or the project web page in
"7 Website" (open index.html in a browser).


--------------------------------------------------------------------------------
REPRODUCE EVERY NUMBER IN CHAPTER 10 (in this order)
--------------------------------------------------------------------------------
    python validate_mjcf.py       MuJoCo vs exact Simscape rebuild, 200 poses   ~10 s
    python sign_convention.py     the A3-A7 sign map: 872 mm -> 4.2 mm          ~5 s
    python dh_vs_cad_fit.py       Section 2.6 redone; base offset = RootGround  ~10 s
                                  (full fit: 4.9 mm, the figure in Section 10.2)
    python validate_urdf.py       corrected URDF vs Simscape, 200 poses         ~10 s
    python run_study.py           replication of the controller study          ~1 min
    python run_robust.py          heavier arm, payloads, friction              ~4 min
    python run_robust.py PDG_I,CTC_I results/robust_integral.json            ~4 min
    python run_contact.py         touch sensing with the momentum observer     ~2 min
    python observer_floor.py      observer residual under model error          ~3 min
    python ros_loop_emulator.py   the ROS 2 loop on the coupled arm            ~6 min
    python make_figures.py        figures into results/figures                 ~30 s
    python render_video.py        the video (needs ffmpeg)                     ~8 min
    python run_control_laws.py    the nine control laws of the slides, torque
                                  level, + the slide-16 PD test (Section 9.11)  ~2 min

run_robust.py needs the output of run_study.py; make_figures.py needs all of them.


--------------------------------------------------------------------------------
FILES
--------------------------------------------------------------------------------
Model
  iiwa_cad.xml            MuJoCo model built from the CAD export (CAD joint convention)
  meshes/                 the nine STL files
  AssemMain_DataFile.m    the Simscape Multibody Link export, the source of truth
  gains.mat               the project's controller gains
  kuka_iiwa14.urdf        the corrected URDF (D-H joint convention)

Code
  smimodel.py             rebuilds the CAD model from the data file; M, g, C by hand
  build_mjcf.py           writes iiwa_cad.xml (options: payload, friction, plate)
  iiwa_mujoco.py          plant, IK, trajectories, controllers IJC PDG CTC PDG_I CTC_I
  iiwa_dynamics.py        M, C qd, g, J, Jdot qd from the URDF (the torque controller's model)
  iiwa_control_laws.py    the nine laws of the slides + reference (same file as in 4 ROS2)
  run_control_laws.py     runs them on the CAD plant, writes results/control_laws.json
  dh.py                   the D-H model of Chapter 2
  fix_inertia_exact.py    rewrites the URDF inertial blocks from the CAD export
  iiwa_kinematics.py      copy of the ROS 2 kinematics module (for the emulator)
  the scripts listed above

Results
  results/*.json          every number in Chapter 10
  results/figures/        the figures in Chapter 10
  results/iiwa_star_IJC_vs_CTC.mp4


--------------------------------------------------------------------------------
JOINT CONVENTION -- READ THIS BEFORE COMPARING ANGLES
--------------------------------------------------------------------------------
In the CAD model, joints A3-A7 turn the opposite way to the D-H table:

    q_CAD = S * q_DH,   S = diag(1, 1, -1, -1, -1, -1, -1)

MATLAB scripts and iiwa_cad.xml use the CAD convention.
Chapters 2-5, the URDF and every ROS 2 topic use the D-H convention.


--------------------------------------------------------------------------------
LIMITS
--------------------------------------------------------------------------------
* Contact is frictionless: with friction a 3 mm point contact chatters in the
  solver whatever the cone model (reported in Section 10.7).
* Friction values are illustrative, not measured.
* Rigid model: no harmonic-drive flexibility, in either engine.
================================================================================
