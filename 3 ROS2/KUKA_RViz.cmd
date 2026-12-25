@echo off
title KUKA - IJC then PDG then CTC
pushd "%~dp0"
wsl -d Ubuntu-22.04 -- bash -lc "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && python3 -u KUKA_RViz.py"
popd
pause
