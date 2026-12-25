cmake_minimum_required(VERSION 3.8)
project(kuka_iiwa14_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The URDF refers to its meshes as
#   package://kuka_iiwa14_description/meshes/<file>.stl
# so urdf/ and meshes/ must land under share/<project> for those to resolve.
install(
  DIRECTORY urdf meshes launch rviz mujoco
  DESTINATION share/${PROJECT_NAME}
)

# Nodes and the kinematics module they import. They all land in the same
# directory, so the nodes add their own directory to sys.path and import
# iiwa_kinematics from there.
install(
  PROGRAMS
    scripts/joint_sweep.py
    scripts/iiwa_plant.py
    scripts/iiwa_mujoco_plant.py
    scripts/iiwa_controller.py
    scripts/iiwa_torque_controller.py
    scripts/iiwa_dynamics.py
    scripts/iiwa_control_laws.py
    scripts/iiwa_kinematics.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
