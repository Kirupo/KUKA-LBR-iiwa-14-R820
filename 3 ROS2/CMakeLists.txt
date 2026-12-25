cmake_minimum_required(VERSION 3.8)
project(kuka_iiwa14_description)

find_package(ament_cmake REQUIRED)

# The URDF sits at the package root and the meshes in meshes/, which is the
# layout make_urdf2.m writes. The URDF refers to them as
# package://kuka_iiwa14_description/meshes/<file>.stl, so they must install
# under share/<project>/meshes for those paths to resolve after a build.
install(FILES kuka_iiwa14.urdf
        DESTINATION share/${PROJECT_NAME}/urdf)

install(DIRECTORY meshes
        DESTINATION share/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

ament_package()
