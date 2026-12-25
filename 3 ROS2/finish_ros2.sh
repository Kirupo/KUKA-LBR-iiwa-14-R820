#!/usr/bin/env bash
# finish_ros2.sh -- clean-slate build of kuka_iiwa14_description inside WSL Ubuntu.
#
# You do NOT run this by hand. Run it from Windows cmd with the single command
# given in the chat:
#
#   wsl -d Ubuntu-22.04 -- bash "/mnt/c/.../ROS2/finish_ros2.sh"

WIN="/mnt/c/Users/HP/OneDrive/Desktop/Classes/AASTU/5th 1st/robotics/Introduction to Robotics 2026/Assigment/KUKA ROBOT 2024/ROS2/kuka_iiwa14_description"
WS="$HOME/ros2_ws"
FAIL=0

line() { echo; echo "---------------------------------------------------------------"; echo " $*"; echo "---------------------------------------------------------------"; }
ok()   { echo "   OK    $*"; }
bad()  { echo "   FAIL  $*"; FAIL=1; }

echo
echo "==============================================================="
echo "  Building kuka_iiwa14_description"
echo "  running inside: $(. /etc/os-release && echo "$PRETTY_NAME")"
echo "  as user       : $(whoami)   home: $HOME"
echo "==============================================================="

line "1. ROS 2"
if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    ok "ROS 2 Humble sourced"
else
    bad "/opt/ros/humble/setup.bash not found -- ROS 2 is not installed here"
    exit 1
fi

line "2. Tools"
if ! command -v colcon >/dev/null 2>&1; then
    echo "   installing colcon (you may be asked for your Ubuntu password)"
    sudo apt update -qq && sudo apt install -y python3-colcon-common-extensions build-essential cmake \
        && ok "colcon installed" || bad "could not install colcon"
else
    ok "colcon present"
fi
MISS=""
for p in rviz2 robot_state_publisher joint_state_publisher joint_state_publisher_gui; do
    ros2 pkg list 2>/dev/null | grep -qx "$p" || MISS="$MISS ros-humble-$(echo "$p" | tr '_' '-')"
done
if [ -n "$MISS" ]; then
    echo "   installing:$MISS"
    sudo apt install -y $MISS && ok "installed$MISS" || bad "could not install$MISS"
    source /opt/ros/humble/setup.bash
else
    ok "rviz2 and the state publishers are present"
fi

line "3. Fresh workspace"
rm -rf "$WS"
mkdir -p "$WS/src" && ok "created $WS/src" || bad "could not create $WS/src"

line "4. Copy the package from the Windows drive"
if [ ! -d "$WIN" ]; then
    bad "source folder not found:"
    echo "        $WIN"
    exit 1
fi
cp -r "$WIN" "$WS/src/" && ok "copied" || bad "copy failed"
chmod +x "$WS/src/kuka_iiwa14_description/scripts/joint_sweep.py" 2>/dev/null
sed -i 's/\r$//' "$WS/src/kuka_iiwa14_description/scripts/joint_sweep.py" \
                 "$WS/src/kuka_iiwa14_description/launch/"*.py 2>/dev/null
ok "made the node executable and stripped Windows line endings"

line "5. Check what was copied"
SRC="$WS/src/kuka_iiwa14_description"
N=$(find "$SRC" -type f 2>/dev/null | wc -l)
M=$(ls "$SRC"/meshes/*.stl 2>/dev/null | wc -l)
U=$(ls "$SRC"/urdf/*.urdf 2>/dev/null | wc -l)
V=$(ls "$SRC"/rviz/*.rviz 2>/dev/null | wc -l)
[ "$N" -ge 21 ] && ok "files  $N (expect 21+)" || bad "files  $N (expect 21+)"
[ "$M" -eq  9 ] && ok "meshes $M (expect 9)"   || bad "meshes $M (expect 9)"
[ "$U" -eq  1 ] && ok "urdf   $U (expect 1)"   || bad "urdf   $U (expect 1)"
[ "$V" -eq  1 ] && ok "rviz   $V (expect 1)"   || bad "rviz   $V (expect 1)"

line "6. Build"
cd "$WS" || exit 1
if colcon build --packages-select kuka_iiwa14_description; then
    ok "colcon build succeeded"
else
    bad "colcon build FAILED -- read the errors above"
    exit 1
fi
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

line "7. Check what was installed"
S="$WS/install/kuka_iiwa14_description/share/kuka_iiwa14_description"
M=$(ls "$S"/meshes/*.stl 2>/dev/null | wc -l)
U=$(ls "$S"/urdf/*.urdf 2>/dev/null | wc -l)
V=$(ls "$S"/rviz/*.rviz 2>/dev/null | wc -l)
L=$(ls "$S"/launch/*.py 2>/dev/null | wc -l)
[ "$M" -eq 9 ] && ok "meshes installed $M (expect 9)" || bad "meshes installed $M (expect 9)"
[ "$U" -eq 1 ] && ok "urdf installed   $U (expect 1)" || bad "urdf installed   $U (expect 1)"
[ "$V" -eq 1 ] && ok "rviz installed   $V (expect 1)" || bad "rviz installed   $V (expect 1)"
[ "$L" -ge 3 ] && ok "launch installed $L (expect 3+)" || bad "launch installed $L (expect 3+)"
ros2 pkg list 2>/dev/null | grep -qx kuka_iiwa14_description \
    && ok "ros2 can see the package" || bad "ros2 pkg list does not show it"

line "8. Make it automatic in future terminals"
grep -q "ros2_ws/install/setup.bash" "$HOME/.bashrc" 2>/dev/null \
    || echo "source $WS/install/setup.bash" >> "$HOME/.bashrc"
grep -q "opt/ros/humble/setup.bash" "$HOME/.bashrc" 2>/dev/null \
    || sed -i '1i source /opt/ros/humble/setup.bash' "$HOME/.bashrc"
ok "~/.bashrc updated"

echo
echo "==============================================================="
if [ "$FAIL" -eq 0 ]; then
    echo "  ALL CHECKS PASSED"
    echo
    echo "  Now run the launch command from the chat to open RViz."
else
    echo "  SOMETHING FAILED -- look for the FAIL lines above and paste them."
fi
echo "==============================================================="
echo
