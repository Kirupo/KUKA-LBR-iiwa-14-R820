#!/usr/bin/env bash
# run_control_laws.sh -- every motion-control law of the course slides, one
# after the other, on the MuJoCo plant over ROS 2, and one table of results.
#
# Run verify_ros2.sh once first (it builds ~/ros2_ws). Then, from Windows cmd,
# WINDOW 1, takes about 9 minutes (up to 25 on a slow PC), nothing to watch (RViz stays closed):
#   wsl -d Ubuntu-22.04 -- bash "/mnt/c/.../ROS2/run_control_laws.sh"
# To stop it early, WINDOW 2:
#   wsl -d Ubuntu-22.04 -- bash "/mnt/c/.../ROS2/stop_ros2.sh"
#
# Writes results_control_laws.txt next to this script.

# the folder this script sits in, wherever it was copied (any PC, any user name)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd)"
[ -d "$HERE/kuka_iiwa14_description" ] || HERE="/mnt/c/Users/HP/OneDrive/Desktop/Classes/AASTU/5th 1st/robotics/Introduction to Robotics 2026/Assigment/KUKA ROBOT 2024/ROS2"
WIN="$HERE"
OUT="$WIN/results_control_laws.txt"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null || { echo "build first: run verify_ros2.sh"; exit 1; }
python3 -c "import mujoco" 2>/dev/null || { echo "MuJoCo missing: pip install mujoco"; exit 1; }

clean() { pkill -9 -f "ros2 launch kuka_iiwa14_description"; pkill -9 -f iiwa_mujoco_plant.py; pkill -9 -f iiwa_torque_controller.py
          pkill -9 -f robot_state_publisher; sleep 2; }
trap clean EXIT

{
echo "MOTION-CONTROL LAWS OF THE COURSE SLIDES, OVER ROS 2, ON THE MUJOCO (CAD) PLANT"
echo "$(date '+%Y-%m-%d %H:%M')   $(. /etc/os-release && echo "$PRETTY_NAME")"
echo
echo "Star of 80 mm radius, 2 s per stroke, second lap (11 s, 5001 samples at 500 Hz)."
echo "Error = distance of the URDF tool point from the desired point."
echo
printf "%-9s %-58s %9s %9s\n" law "what it is" "mean mm" "max mm"
} | tee "$OUT"

for law in ijc rmrc pd pd_g id_pd id_pid op_pd_g op_pd_gx op_id; do
    ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=$law rviz:=false >/tmp/law.log 2>&1 & disown
    # wait for the second lap of the star (about 45 s on a fast PC, up to ~3 min on a slow one)
    for i in $(seq 1 120); do
        sleep 2
        grep -q "lap 2 \[$law\]" /tmp/law.log && break
        grep -q "process has died" /tmp/law.log && break
    done
    clean
    what=$(grep -o "law '$law': [^|]*" /tmp/law.log | head -1 | sed "s/law '$law': //")
    line=$(grep -o "lap 2 \[$law\]  tracking: max [0-9.]* mm, mean [0-9.]*" /tmp/law.log | head -1)
    [ -z "$line" ] && line=$(grep -o "lap 1 \[$law\]  tracking: max [0-9.]* mm, mean [0-9.]*" /tmp/law.log | head -1)
    mx=$(echo "$line" | awk '{print $6}'); mn=$(echo "$line" | awk '{print $NF}')
    printf "%-9s %-58s %9s %9s\n" "$law" "$what" "${mn:--}" "${mx:--}" | tee -a "$OUT"
done

{
echo
echo "Holding the home pose (path:=hold), joint error q - q_d in degrees:"
} | tee -a "$OUT"
for law in pd pd_g; do
    timeout 25 ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=$law path:=hold rviz:=false >/tmp/law.log 2>&1
    clean
    echo "  $law: $(grep -o 'hold:.*' /tmp/law.log | tail -1 | sed 's/hold: q - q_d \[deg\] = //')" | tee -a "$OUT"
done
echo | tee -a "$OUT"
echo "saved: $OUT"
