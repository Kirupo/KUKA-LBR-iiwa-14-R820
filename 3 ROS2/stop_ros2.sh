#!/usr/bin/env bash
# stop_ros2.sh -- stop every ROS 2 node from this project and prove it.
#
# Run from Windows cmd (WINDOW 2):
#   wsl -d Ubuntu-22.04 -- bash "/mnt/c/.../ROS2/stop_ros2.sh"
#
# Why a script and not a one-liner: `pkill -f iiwa_` matches against the whole
# command line, so a one-liner containing that text kills the very shell that
# is running it, and the terminal hangs with nothing left to return a prompt.
# Inside a script the shell's command line is just the script's path, so there
# is nothing for the pattern to match.

echo
echo "stopping ROS 2 nodes ..."

pkill -9 -f iiwa_plant.py                    2>/dev/null
pkill -9 -f iiwa_mujoco_plant.py      2>/dev/null
pkill -9 -f iiwa_controller.py        2>/dev/null
pkill -9 -f iiwa_torque_controller.py 2>/dev/null
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null   # stale Fast-DDS shared memory
pkill -9 -f joint_sweep.py            2>/dev/null
# -f matches the whole command line, which is safe here because this shell's
# command line is just the script path. Two passes: a launch process can hand
# a child off between the kill and the check.
for pass_no in 1 2; do
    pkill -9 -f rviz2                 2>/dev/null
    pkill -9 -f robot_state_publisher 2>/dev/null
    pkill -9 -f joint_state_publisher 2>/dev/null
    pkill -9 -f "ros2 launch kuka"    2>/dev/null
    sleep 2
done

# A process that has already died but whose parent never reaped it shows up in
# pgrep as a zombie (state Z). It holds no memory, no window and no topics, and
# SIGKILL does nothing to it -- it is already dead. Counting those as "still
# running" sends you chasing something that is not there, so separate them out.
ALIVE=""
ZOMBIE=0
for pid in $(pgrep -f 'iiwa_plant|iiwa_mujoco_plant|iiwa_controller|iiwa_torque_controller|joint_sweep|rviz2|robot_state_publisher|ros2 launch kuka' 2>/dev/null); do
    st=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ')
    case "$st" in
        Z*) ZOMBIE=$((ZOMBIE + 1)) ;;
        "") ;;
        *)  ALIVE="$ALIVE$(ps -o pid=,args= -p "$pid" 2>/dev/null)
" ;;
    esac
done

echo
if [ -z "$ALIVE" ]; then
    echo "   CLEAN - nothing from this project is running."
    [ "$ZOMBIE" -gt 0 ] && echo "   ($ZOMBIE zombie process(es) ignored - already dead, harmless)"
else
    echo "   STILL ALIVE:"
    echo "$ALIVE" | sed '/^$/d; s/^/     /'
    echo
    echo "   Run once more. If they persist, clear everything with this from"
    echo "   Windows cmd (closes all WSL, takes about 5 seconds):"
    echo "       wsl --shutdown"
fi
[ "$ZOMBIE" -gt 0 ] && [ -n "$ALIVE" ] && echo "   ($ZOMBIE zombie(s) ignored)"
echo
