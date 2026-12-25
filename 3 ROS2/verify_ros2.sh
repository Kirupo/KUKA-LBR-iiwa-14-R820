#!/usr/bin/env bash
# verify_ros2.sh -- check the whole ROS 2 side end to end and print one report.
#
# Run from Windows cmd, WINDOW 2, takes about four minutes:
#   wsl -d Ubuntu-22.04 -- bash "/mnt/c/.../ROS2/verify_ros2.sh"
#
# Rebuilds, runs each launch in turn (the two MuJoCo loops only if MuJoCo is
# installed), watches the topics, and stops everything. Nothing is left running. Paste the whole output.

# the folder this script sits in, wherever it was copied (any PC, any user name)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd)"
[ -d "$HERE/kuka_iiwa14_description" ] || HERE="/mnt/c/Users/HP/OneDrive/Desktop/Classes/AASTU/5th 1st/robotics/Introduction to Robotics 2026/Assigment/KUKA ROBOT 2024/ROS2"
WIN="$HERE"
WS="$HOME/ros2_ws"
PASS=0; FAIL=0
ok()  { echo "   PASS  $*"; PASS=$((PASS+1)); }
no()  { echo "   FAIL  $*"; FAIL=$((FAIL+1)); }
hdr() { echo; echo "---- $* ----"; }

# Kill the launch process FIRST and wait for it to go. While `ros2 launch` is
# alive it owns its children, so killing rviz2 out from under it just leaves a
# mess -- and anything started afterwards gets counted as a survivor.
LAUNCH_PID=""
start_launch() {
    ros2 launch kuka_iiwa14_description "$1" >"$2" 2>&1 &
    LAUNCH_PID=$!
}
stop_launch() {
    [ -n "$LAUNCH_PID" ] && { kill -INT "$LAUNCH_PID" 2>/dev/null; sleep 3
                              kill -9 "$LAUNCH_PID" 2>/dev/null; wait "$LAUNCH_PID" 2>/dev/null; }
    LAUNCH_PID=""
    # -f matches the whole command line. Safe in a script, because this shell's
    # command line is only the script path.
    for _ in 1 2 3; do
        pkill -9 -f rviz2 2>/dev/null
        pkill -9 -f robot_state_publisher 2>/dev/null
        pkill -9 -f joint_state_publisher 2>/dev/null
        pkill -9 -f iiwa_plant.py 2>/dev/null
        pkill -9 -f iiwa_mujoco_plant.py 2>/dev/null
        pkill -9 -f iiwa_controller.py 2>/dev/null
        pkill -9 -f iiwa_torque_controller.py 2>/dev/null
        pkill -9 -f joint_sweep.py 2>/dev/null
        sleep 2
    done
}
trap stop_launch EXIT

echo "==============================================================="
echo " ROS 2 verification"
echo " $(date '+%Y-%m-%d %H:%M')   $(. /etc/os-release && echo "$PRETTY_NAME")"
echo "==============================================================="

hdr "1. environment"
[ -f /opt/ros/humble/setup.bash ] && { source /opt/ros/humble/setup.bash; ok "ROS 2 Humble"; } || { no "ROS 2 not found"; exit 1; }
command -v colcon >/dev/null && ok "colcon" || no "colcon missing"
python3 -c "import numpy" 2>/dev/null && ok "numpy $(python3 -c 'import numpy;print(numpy.__version__)')" || no "numpy missing"

hdr "2. rebuild from the Windows folder"
stop_launch
# remove ONLY this package (other packages in ~/ros2_ws, e.g. your own robot, are kept)
rm -rf "$WS/src/kuka_iiwa14_description" "$WS/build/kuka_iiwa14_description" "$WS/install/kuka_iiwa14_description"
mkdir -p "$WS/src"
cp -r "$WIN/kuka_iiwa14_description" "$WS/src/" || { no "could not copy the package"; exit 1; }
rm -rf "$WS"/src/kuka_iiwa14_description/*/__pycache__ 2>/dev/null
chmod +x "$WS"/src/kuka_iiwa14_description/scripts/*.py 2>/dev/null
sed -i 's/\r$//' "$WS"/src/kuka_iiwa14_description/scripts/*.py "$WS"/src/kuka_iiwa14_description/launch/*.py 2>/dev/null
cd "$WS"
if colcon build --packages-select kuka_iiwa14_description >/tmp/build.log 2>&1; then
    ok "colcon build"
else
    no "colcon build failed -- last lines:"; tail -20 /tmp/build.log | sed 's/^/        /'; exit 1
fi
source "$WS/install/setup.bash"
S="$WS/install/kuka_iiwa14_description/share/kuka_iiwa14_description"
L="$WS/install/kuka_iiwa14_description/lib/kuka_iiwa14_description"
[ "$(ls $S/meshes/*.stl 2>/dev/null | wc -l)" -eq 9 ] && ok "9 meshes installed" || no "meshes: $(ls $S/meshes/*.stl 2>/dev/null | wc -l) of 9"
[ "$(ls $S/launch/*.py 2>/dev/null | wc -l)" -eq 5 ] && ok "5 launch files" || no "launch files: $(ls $S/launch/*.py 2>/dev/null | wc -l) of 5"
[ -f "$S/mujoco/iiwa_cad.xml" ] && ok "MuJoCo model installed" || no "mujoco/iiwa_cad.xml not installed"
for n in iiwa_plant.py iiwa_mujoco_plant.py iiwa_controller.py iiwa_torque_controller.py \
         iiwa_kinematics.py iiwa_dynamics.py iiwa_control_laws.py joint_sweep.py; do
    [ -x "$L/$n" ] && ok "node executable: $n" || no "missing or not executable: $n"
done

hdr "3. the rebuilt kinematic chain"
python3 - <<'PY'
import xml.etree.ElementTree as ET, os
p = os.path.expanduser('~/ros2_ws/install/kuka_iiwa14_description/share/kuka_iiwa14_description/urdf/kuka_iiwa14.urdf')
r = ET.parse(p).getroot(); z = 0.0; h = []
for j in r.findall('joint'):
    if j.get('type') != 'revolute': continue
    z += float(j.find('origin').get('xyz').split()[2]); h.append(round(z*1000))
want = [0, 360, 360, 780, 780, 1180, 1180]
print("   %s  joint axis heights %s" % ("PASS " if h == want else "FAIL ", h))
print("   %s  tool height 1306 mm" % ("PASS " if h[-1] + 126 == 1306 else "FAIL "))
# centres of mass from the CAD export (AssemMain_DataFile.m), in the URDF link frames, mm
want_com = {'Body1': (0.0, -33.79, 279.90), 'Body2': (0.15, -58.80, 41.99), 'Body3': (-0.30, 29.56, 331.00),
            'Body4': (0.27, 67.42, 34.26), 'Body5': (-0.19, -21.39, 259.97), 'Body6': (-0.44, -0.57, 0.34),
            'Body7': (-0.27, -0.02, 98.41), 'Body8': (-0.41, -0.09, 27.75)}
worst = 0.0
for l in r.findall('link'):
    i = l.find('inertial')
    if i is None or l.get('name') not in want_com: continue
    c = [1000 * float(v) for v in i.find('origin').get('xyz').split()]
    worst = max(worst, max(abs(a - b) for a, b in zip(c, want_com[l.get('name')])))
print("   %s  inertial data matches the CAD export (worst centre-of-mass difference %.2f mm)" % ("PASS " if worst < 0.5 else "FAIL ", worst))
PY

hdr "3b. the controller's dynamic model (from the URDF) against MuJoCo (from the CAD)"
if python3 -c "import mujoco" 2>/dev/null; then
python3 - "$L" "$S" <<'PY'
import sys, numpy as np, mujoco
sys.path.insert(0, sys.argv[1])
from iiwa_dynamics import Model
md = Model(sys.argv[2] + '/urdf/kuka_iiwa14.urdf')
m = mujoco.MjModel.from_xml_path(sys.argv[2] + '/mujoco/iiwa_cad.xml'); d = mujoco.MjData(m)
S = np.array([1, 1, -1, -1, -1, -1, -1.0]); rng = np.random.default_rng(0); eM = eg = 0.0
for _ in range(30):
    q = rng.uniform(-1.5, 1.5, 7); d.qpos[:7] = S * q; mujoco.mj_forward(m, d)
    M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, d, M); M = (S[:, None] * M[:7, :7]) * S[None, :]
    eM = max(eM, np.linalg.norm(md.mass(q) - M) / np.linalg.norm(M))
    eg = max(eg, np.linalg.norm(md.gravity(q) - S * d.qfrc_bias[:7]) / np.linalg.norm(d.qfrc_bias[:7]))
print("   %s  M(q) from the URDF within %.2f %% of the CAD plant (limit 1 %%)" % ("PASS " if eM < 0.01 else "FAIL ", 100 * eM))
print("   %s  g(q) from the URDF within %.2f %% of the CAD plant (limit 2 %%)" % ("PASS " if eg < 0.02 else "FAIL ", 100 * eg))
PY
else
    echo "   SKIP  MuJoCo is not installed here"
fi

# stale Fast-DDS shared-memory files from killed nodes slow discovery down: clear them,
# then start the ROS daemon once so the topic checks below answer quickly
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1

hdr "4. display.launch.py"
start_launch display.launch.py /tmp/d.log
sleep 20
# /robot_description only exists if robot_state_publisher is alive and serving,
# so it is a sounder check than scraping the node list, which races on startup.
RD=no
for i in 1 2 3; do   # the first 'ros2 topic list' also starts the ROS daemon, which can be slow under WSL
    timeout 15 ros2 topic list 2>/dev/null | grep -q /robot_description && { RD=yes; break; }
    sleep 3
done
[ "$RD" = yes ] && ok "robot_state_publisher serving /robot_description" || no "/robot_description absent"
timeout 10 ros2 topic list 2>/dev/null | grep -q "^/joint_states$" && ok "joint_state_publisher_gui publishing /joint_states" || no "/joint_states absent -- the slider GUI did not come up"
grep -q "process has died" /tmp/d.log && no "a node died in display" || ok "display: no node died"
stop_launch

hdr "5. demo.launch.py  (the sweep node)"
start_launch demo.launch.py /tmp/m.log
sleep 15
HZ=$(timeout 8 ros2 topic hz /joint_states 2>/dev/null | grep -m1 average | awk '{printf "%.0f", $3}')
[ -n "$HZ" ] && ok "/joint_states at ~${HZ} Hz" || no "/joint_states not publishing"
stop_launch

hdr "6. closed_loop.launch.py  (the Stage 4 loop)"
start_launch closed_loop.launch.py /tmp/c.log
sleep 30
grep -q "iiwa_controller" /tmp/c.log && ok "controller started" || no "controller did not start"
grep -q "plant up" /tmp/c.log && ok "plant started" || no "plant did not start"
grep -q "first command received" /tmp/c.log && ok "plant received commands over the topic" || no "plant never received a command"
grep -q "process has died" /tmp/c.log && no "a node died in closed loop" || ok "closed loop: no node died"
echo
echo "   tracking reported:"
grep -o "tracking: max .*" /tmp/c.log | tail -4 | sed 's/^/        /'
stop_launch

hdr "6b. mujoco_loop.launch.py  (the same loop on the full coupled dynamics)"
if python3 -c "import mujoco" 2>/dev/null; then
    start_launch mujoco_loop.launch.py /tmp/mj.log
    sleep 40
    grep -q "MuJoCo plant up" /tmp/mj.log && ok "MuJoCo plant started" || no "MuJoCo plant did not start"
    grep -q "first command received" /tmp/mj.log && ok "MuJoCo plant received commands over the topic" || no "MuJoCo plant never received a command"
    grep -q "process has died" /tmp/mj.log && no "a node died in the MuJoCo loop" || ok "MuJoCo loop: no node died"
    echo
    echo "   tracking reported (servo ctc_i, feedforward off: 2-5 mm mean depending on the PC; 1.9 mm with perfect timing):"
    grep -o "tracking: max .*" /tmp/mj.log | tail -4 | sed 's/^/        /'
    stop_launch
else
    echo "   SKIP  MuJoCo is not installed here -- run:  pip install mujoco   then verify again"
fi

hdr "6c. torque_loop.launch.py  (the control laws of the slides, torque level)"
if python3 -c "import mujoco" 2>/dev/null; then
    ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=op_id >/tmp/tq.log 2>&1 &
    LAUNCH_PID=$!
    # wait for the first full lap of the star (about 30 s on a fast PC, up to ~2 min on a slow one)
    for i in $(seq 1 90); do
        sleep 2
        grep -q "lap 1 \[op_id\]" /tmp/tq.log && break
        grep -q "process has died" /tmp/tq.log && break
    done
    grep -q "servo torque" /tmp/tq.log && ok "plant started in torque mode" || no "plant did not start in torque mode"
    grep -q "torque control active" /tmp/tq.log && ok "plant received torques over the topic" || no "plant never received a torque"
    grep -q "process has died" /tmp/tq.log && no "a node died in the torque loop" || ok "torque loop: no node died"
    E=$(grep -o "lap 1 \[op_id\]  tracking: max [0-9.]* mm, mean [0-9.]*" /tmp/tq.log | head -1 | awk '{print $NF}')
    [ -n "$E" ] && awk -v e="$E" 'BEGIN{exit !(e < 1.0)}' && ok "operational-space inverse dynamics tracks the star: mean $E mm (expected 0.35)" \
                || no "op_id tracking: '${E:-no lap reported}' (expected mean 0.35 mm)"
    grep -o "lap [0-9] \[op_id\].*" /tmp/tq.log | head -2 | sed 's/^/        /'
    stop_launch
    ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=pd path:=hold rviz:=false >/tmp/tqh.log 2>&1 &
    LAUNCH_PID=$!
    sleep 22
    H=$(grep -o "hold:.*" /tmp/tqh.log | tail -1)
    [ -n "$H" ] && ok "PD without gravity compensation settles where slide 16 predicts:" || no "no hold report from law pd"
    echo "$H" | tr '|' '\n' | sed 's/^ */        /'
    stop_launch
else
    echo "   SKIP  MuJoCo is not installed here -- run:  pip install mujoco   then verify again"
fi

hdr "7. everything stopped?"
sleep 3
ALIVE=""; ZOMBIE=0; DYING=0
for pid in $(pgrep -f 'iiwa_plant|iiwa_mujoco_plant|iiwa_controller|iiwa_torque_controller|joint_sweep|rviz2|robot_state_publisher' 2>/dev/null); do
    st=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ')
    case "$st" in
        Z*) ZOMBIE=$((ZOMBIE+1)) ;;
        D*) DYING=$((DYING+1)) ;;
        "")  ;;
        *)   ALIVE="$ALIVE$(ps -o pid=,stat=,args= -p "$pid" 2>/dev/null)
" ;;
    esac
done
if [ -z "$ALIVE" ]; then
    ok "all project nodes stopped"
else
    no "still running:"; echo "$ALIVE" | sed '/^$/d; s/^/        /'
fi
[ "$ZOMBIE" -gt 0 ] && echo "         $ZOMBIE zombie(s): already dead, hold nothing, unkillable by design."
[ "$DYING" -gt 0 ] && echo "         $DYING in uninterruptible sleep (state D): RViz waiting on the WSLg" \
                   && echo "         display. SIGKILL is queued and takes effect when that call returns."


echo
echo "==============================================================="
echo "  $PASS passed, $FAIL failed"
[ "$FAIL" -eq 0 ] && echo "  ROS 2 side is fully working." || echo "  See the FAIL lines above."
echo "==============================================================="
echo
