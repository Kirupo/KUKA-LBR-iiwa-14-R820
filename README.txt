================================================================================
INTRODUCTION TO ROBOTICS (EMEg5107) - FINAL PROJECT
Section B - KUKA LBR iiwa 14 R820 welding robot
================================================================================

GROUP MEMBERS
  1. Habtemariam Getnet    ETS0689/15
  2. Hailegiorgis Tesfaye  ETS0607/15
  3. Kirubel Girma         ETS0789/15
  4. Mikiyas Elias         ETS0939/15
  5. Mohammed Yimer        ETS0971/15
  6. Hiwot Enkuye          ETS0701/15

Submitted to: Mr. Mulat Tigabu                                  December 2026


--------------------------------------------------------------------------------
START HERE
--------------------------------------------------------------------------------
  1. Read      Section B KUKA LBR iiwa 14 R820.pdf               (the report)
  2. Present   Section B KUKA LBR iiwa 14 R820 (presentation).pptx
  3. Show      the live dashboard
                 online : https://claude.ai/artifact/KfWrtFQ143x7wKtuyvKrSu
                 offline: double-click  7 Website\lab\open_lab.bat
  4. Show      MATLAB picture: in 1 MATLAB Simulation, run Show_KUKA_Star
  5. Run       ROS 2 welding-tip demo: double-click 4 ROS2\KUKA_RViz.cmd


--------------------------------------------------------------------------------
WHAT IS IN THIS FOLDER
--------------------------------------------------------------------------------
  Section B KUKA LBR iiwa 14 R820.pdf
      The final report, 114 pages: robot system, forward and inverse
      kinematics, Jacobian, trajectory generation, dynamic model, control
      (independent joint, PD + gravity, computed torque), MATLAB/Simscape
      simulation, ROS 2 implementation with all nine control laws of the
      course slides at torque level, and independent verification in MuJoCo.
      Code listings in the appendices.

  Section B KUKA LBR iiwa 14 R820 (presentation).pptx
      16-slide presentation of the whole project, with speaker notes under
      each slide.

  Section B KUKA LBR iiwa 14 R820 (progress report, Nov 2026).pdf
      The earlier progress report (up to trajectory generation). Superseded
      by the final report; kept for reference.

  KUKA_iiwa14_ROS2_for_friend.zip
      The ROS 2 package plus setup, verify, run and stop scripts, ready to
      unzip on another PC. Follow FRIEND_PC_SETUP.txt inside it.

  1 MATLAB Simulation/   Simscape Multibody model (AssemMain.slx) and every
                         script that produces the results in the report.
  2 Results/             Outputs of those scripts (text, CSV, figures), so the
                         numbers can be checked without running MATLAB.
  3 CAD SolidWorks/      SolidWorks assembly and parts. Everything in the
                         report traces back to this model.
  4 ROS2/                ROS 2 Humble package kuka_iiwa14_description: URDF,
                         meshes, controller and MuJoCo plant nodes, launch
                         files, RViz config and scripts. HOW_TO_RUN.txt has
                         every command; FRIEND_PC_SETUP.txt installs it on a
                         new PC from zero.
  5 Report Source/       LaTeX source of the report (one file per chapter,
                         figures, code). report-latex-source.zip opens in
                         Overleaf.
  6 MuJoCo/              The robot rebuilt in MuJoCo from the CAD export:
                         verification against Simulink, the nine control laws,
                         robustness, contact detection. HOW_TO_RUN.txt has
                         every command.
  7 Website/             index.html   project page (open in any browser):
                                      MuJoCo results, video, figures, and a
                                      link to the torque lab.
                         lab/         the interactive torque control lab
                                      (3D robot, nine laws, error and joint
                                      torques). Start with open_lab.bat.


--------------------------------------------------------------------------------
KEY RESULTS
--------------------------------------------------------------------------------
  MATLAB/Simulink, max torch error on the straight weld line (trajectory B):
      independent joint PID 45.86 mm   PD + gravity 13.73 mm
      computed torque 0.018 mm
  MuJoCo reproduces these to hundredths of a millimetre (report Table 10.1).

  ROS 2 torque loop, star, mean / max tool error (mm), report Table 9.8:
      ijc 3.30/8.72   rmrc 3.29/8.71   pd 177.6/194.05   pd_g 1.95/3.59
      id_pd 0.35/0.46   id_pid 0.04/0.11   op_pd_g 5.87/15.04
      op_pd_gx 1.07/1.71   op_id 0.35/0.41
  Plain PD sags as slide 16 predicts: joint 2 offset +7.827 deg predicted,
  +7.823 deg measured (176.7 mm at the torch; 0.41 mm with gravity added).

  Automated checks: ROS 2 verify_ros2.sh 32/32 passed,
                    MuJoCo verify_mujoco.py 17/17 passed.


--------------------------------------------------------------------------------
HOW TO RUN - use two cmd windows: W1 runs things, W2 stops things
--------------------------------------------------------------------------------
P = this folder:
  C:\Users\HP\OneDrive\Desktop\Classes\AASTU\5th 1st\robotics\Introduction to Robotics 2026\Assigment\Section B KUKA LBR iiwa 14 R820

A) MATLAB  (MATLAB with Simulink, Simscape Multibody, Robotics System Toolbox)
   Set "1 MATLAB Simulation" as the MATLAB Current Folder.

   Show the saved "Same star, three controllers" figure:
     Show_KUKA_Star

   From the project root in MATLAB, the equivalent command is:
     run(fullfile('1 MATLAB Simulation','Show_KUKA_Star.m'))

   This reads 2 Results\Simulation\fig_star_compare.png without running a
   simulation. The image shows the original MATLAB measurement frame.
   For a fresh simulation run star_compare in a working copy. It writes
   results and may give different values with the current gains.mat.

   Other MATLAB scripts (tune_gains overwrites gains.mat):
     kinematics_report      D-H, FK, Jacobian, D-H vs CAD at 40 poses  (seconds)
     ik_report              inverse kinematics                          (seconds)
     lecture_trajectories   the four point-to-point profiles            (seconds)
     dynamics_report        M, C, g checked against inverseDynamics     (seconds)
     tune_gains             gains from worst-case inertia -> gains.mat  (~1 min)
     run_control_tests      trajectories A and B, three controllers     (~4 min)
     weld_demo              three weld targets                          (~1 min)
     star_demo              the five-pointed star                       (~2 min)
   Or press Run on AssemMain.slx to watch the arm move.
   Keep the STEP files next to AssemMain.slx, or the geometry will not show.

B) ROS 2  (Humble in Ubuntu 22.04 under WSL2; RViz opens on the desktop)
   TEACHER DEMO - IJC, then PDG, then CTC at the welding-wire tip

   Double-click KUKA_RViz.cmd inside 4 ROS2. Or open Windows CMD in
   4 ROS2 and run:
     KUKA_RViz.cmd

   From Windows CMD in the project root:
     "4 ROS2\KUKA_RViz.cmd"

   From Windows CMD in any directory on this PC:
     "C:\Users\HP\OneDrive\Desktop\Classes\AASTU\5th 1st\robotics\Introduction to Robotics 2026\Assigment\Section B KUKA LBR iiwa 14 R820\4 ROS2\KUKA_RViz.cmd"

   Equivalent command inside 4 ROS2 if using the Ubuntu terminal:
     source /opt/ros/humble/setup.bash
     source ~/ros2_ws/install/setup.bash
     python3 -u KUKA_RViz.py

   Keep the .cmd, .py and kuka_iiwa14_description folder together.
   The installed workspace provides the URDF, meshes and MuJoCo model.
   The project provides the launch file, RViz view, plant and controller.
   Each comparison starts at seven zero angles (straight up) and moves
   smoothly to the first star point. The bent pose defines the reachable
   star centre. The simulation waits for matching torque commands.
   Software rendering avoids the WSL graphics driver issue on this PC.
   The launcher waits for a visible RViz window, runs one full star, closes
   the window and repeats for the next controller. Allow several minutes.
   Watch CMD for the current controller and the final error summary.
   Press Ctrl+C in CMD to cancel. Run only one demo at a time.

   The grey reference, orange measured trail and reported position error
   use the end of Welder.stl. Its offset in the Body8 frame is approximately
   [-14.1413, 0, 122.8530] mm. The offset rotates with the tool.
   Earlier ROS results above use the original mounting frame. The archived
   MATLAB plot and those results are not new welding-tip measurements.

   For a single controller from a sourced Ubuntu terminal inside 4 ROS2:
     LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe ros2 launch ./kuka_iiwa14_description/launch/torque_loop.launch.py weld_tip:=true law:=ijc

   Substitute pd_g for PDG or id_pd for CTC. Stop with Ctrl+C.
   To run all three without RViz from the same sourced terminal:
     python3 -B run_three.py --headless

   For first-time setup on another computer see 4 ROS2\FRIEND_PC_SETUP.txt.
   For the original verification workflow run bash verify_ros2.sh from
   4 ROS2 in Ubuntu before the demo, never while a simulation is active.

C) MuJoCo  (runs directly on Windows: pip install mujoco numpy scipy matplotlib trimesh pillow)
   [W1]  cd /d "P\6 MuJoCo"
   [W1, 3-8 min]   python verify_mujoco.py      (expect 17 passed)
   [W1, until window closed]  python view_mujoco.py                  star, CTC
                              python view_mujoco.py --ctrl IJC       star, IJC
                              python view_mujoco.py --law op_id      a ROS 2 law
                              python view_mujoco.py --contact        torch on plate
   [W2]  close the MuJoCo window, or Ctrl+C in W1
   Full list: 6 MuJoCo\HOW_TO_RUN.txt

D) Website / dashboard
   index.html: double-click 7 Website\index.html.
   Torque lab: double-click 7 Website\lab\open_lab.bat (needs Python); it
   opens http://localhost:8765/index.html. Stop: close the black window.
   Online copy: https://claude.ai/artifact/KfWrtFQ143x7wKtuyvKrSu

E) Rebuild the report
   In "5 Report Source": pdflatex main (three times), or upload
   report-latex-source.zip to Overleaf.


--------------------------------------------------------------------------------
NOTES AND LIMITATIONS
--------------------------------------------------------------------------------
* D-H offsets (360, 420, 400, 126 mm) were measured from our CAD model.
  Robot data in Chapter 1 (payload, reach, repeatability) are KUKA's values.
* JOINT CONVENTION. In the CAD/Simscape model joints A3-A7 turn the opposite
  way to the D-H table: q_CAD = S q_DH, S = diag(1,1,-1,-1,-1,-1,-1). MATLAB
  uses the CAD convention; the report's kinematics, the URDF and ROS 2 use
  D-H. Report Section 2.6.1.
* CAD parts carry SolidWorks' default density (1.00 g/cm^3): 23.8 kg in
  total (18.29 kg moving) against a catalogue 30 kg. Sections 6.3 and 10.2.
* In MATLAB the computed-torque controller and the plant share one model, so
  its results are optimistic. In the ROS 2 loop the controller uses the URDF
  model and the plant the CAD model, a real ~1 % model error; Chapter 10
  tests larger errors (payload, friction).
* Chapter 8 errors are at the torch mounting frame, 35 mm inside link 7; at
  the nozzle tip they are 28-44 % larger (Chapter 10).
================================================================================
