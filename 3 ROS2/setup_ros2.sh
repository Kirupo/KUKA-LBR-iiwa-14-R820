#!/usr/bin/env bash
# setup_ros2.sh -- install ROS 2 Humble in WSL Ubuntu 22.04 and build the
#                  kuka_iiwa14_description package.
#
# RUN IT INSIDE UBUNTU (WSL), not in Windows cmd:
#
#     bash "/mnt/c/<the folder you copied>/setup_ros2.sh"
#
# It finds the package next to itself, so the folder can be anywhere on any PC.
#
# Add "full" to install ros-humble-desktop (~3 GB) instead of the lean set
# (~1 GB). The lean set is everything this project needs.
#
#     ./setup_ros2.sh full

set -u
INSTALL_MODE="${1:-lean}"

# the folder this script sits in, wherever it was copied (any PC, any user name)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd)"
[ -d "$HERE/kuka_iiwa14_description" ] || HERE="/mnt/c/Users/HP/OneDrive/Desktop/Classes/AASTU/5th 1st/robotics/Introduction to Robotics 2026/Assigment/KUKA ROBOT 2024/ROS2"
WIN_PKG="$HERE/kuka_iiwa14_description"
WS="$HOME/iiwa_ws"

step() { echo; echo "=============================================================="; echo " $*"; echo "=============================================================="; }
ok()   { echo "  [ OK ] $*"; }
bad()  { echo "  [FAIL] $*"; }
die()  { bad "$*"; echo; echo "Stopped. Paste the output above if you need help."; exit 1; }

#-----------------------------------------------------------------------
step "0. Check we are in the right place"
#-----------------------------------------------------------------------
if [ ! -f /etc/os-release ]; then die "not a Linux system -- run this inside WSL Ubuntu"; fi
. /etc/os-release
echo "  distro : $NAME $VERSION"
CODENAME="${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}"
echo "  codename: $CODENAME"
if [ "$CODENAME" != "jammy" ]; then
    bad "this script targets Ubuntu 22.04 (jammy); you have '$CODENAME'"
    echo "  ROS 2 Humble needs jammy. For 24.04 use Jazzy instead -- tell me and"
    echo "  I will adjust the script."
    exit 1
fi
ok "Ubuntu 22.04 jammy"

if command -v ros2 >/dev/null 2>&1; then
    ok "ros2 already on PATH -- skipping to the build step"
    SKIP_INSTALL=1
else
    SKIP_INSTALL=0
fi

#-----------------------------------------------------------------------
if [ "$SKIP_INSTALL" -eq 0 ]; then
step "1. Locale (ROS 2 needs UTF-8)"
#-----------------------------------------------------------------------
sudo apt update -qq || die "apt update failed -- check your internet connection"
sudo apt install -y -qq locales >/dev/null
sudo locale-gen en_US en_US.UTF-8 >/dev/null
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
ok "locale set to en_US.UTF-8"

#-----------------------------------------------------------------------
step "2. Enable the universe repository"
#-----------------------------------------------------------------------
sudo apt install -y -qq software-properties-common curl gnupg lsb-release >/dev/null \
    || die "could not install the base tools"
sudo add-apt-repository -y universe >/dev/null 2>&1
ok "universe enabled"

#-----------------------------------------------------------------------
step "3. Add the ROS 2 apt repository"
#-----------------------------------------------------------------------
# The current method uses the ros2-apt-source .deb, which carries the signing
# key and the sources.list entry. The old manual keyring method is deprecated.
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | grep -F '"tag_name"' | awk -F'"' '{print $4}')
if [ -z "$ROS_APT_SOURCE_VERSION" ]; then
    die "could not reach GitHub to find the ros-apt-source version"
fi
echo "  ros-apt-source version: $ROS_APT_SOURCE_VERSION"
curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb" \
    || die "could not download ros2-apt-source.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb >/dev/null || die "dpkg -i failed"
sudo apt update -qq || die "apt update failed after adding the ROS repo"
ok "ROS 2 apt repository added"

#-----------------------------------------------------------------------
step "4. Install ROS 2 Humble  (this is the long download)"
#-----------------------------------------------------------------------
if [ "$INSTALL_MODE" = "full" ]; then
    echo "  mode: FULL  -- ros-humble-desktop, about 3 GB"
    PKGS="ros-humble-desktop ros-dev-tools python3-colcon-common-extensions"
else
    echo "  mode: LEAN  -- about 1 GB, everything this project needs"
    PKGS="ros-humble-ros-base \
          ros-humble-rviz2 \
          ros-humble-robot-state-publisher \
          ros-humble-joint-state-publisher \
          ros-humble-joint-state-publisher-gui \
          ros-humble-xacro \
          python3-colcon-common-extensions \
          build-essential cmake"
fi
echo "  packages: $(echo $PKGS | tr -s ' ')"
echo
sudo apt install -y $PKGS || die "ROS 2 install failed -- see the apt errors above"
ok "ROS 2 Humble installed"

#-----------------------------------------------------------------------
step "5. Source ROS 2 automatically in every new shell"
#-----------------------------------------------------------------------
if ! grep -q "source /opt/ros/humble/setup.bash" "$HOME/.bashrc" 2>/dev/null; then
    echo "source /opt/ros/humble/setup.bash" >> "$HOME/.bashrc"
    ok "added to ~/.bashrc"
else
    ok "already in ~/.bashrc"
fi
fi  # end SKIP_INSTALL

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
command -v ros2 >/dev/null 2>&1 || die "ros2 still not on PATH after sourcing"
ok "ros2 command available"

#-----------------------------------------------------------------------
step "5b. Make sure the pieces this project needs are present"
#-----------------------------------------------------------------------
# Runs even when ROS 2 was already installed, because an existing install may
# be ros-base only -- no colcon, no RViz, no state publishers.
NEED=""
command -v colcon >/dev/null 2>&1 || NEED="$NEED python3-colcon-common-extensions"
command -v cmake  >/dev/null 2>&1 || NEED="$NEED build-essential cmake"
for p in rviz2 robot_state_publisher joint_state_publisher joint_state_publisher_gui; do
    if ! ros2 pkg list 2>/dev/null | grep -qx "$p"; then
        NEED="$NEED ros-humble-$(echo "$p" | tr '_' '-')"
    fi
done
if [ -n "$NEED" ]; then
    echo "  missing:$NEED"
    sudo apt update -qq
    # shellcheck disable=SC2086
    sudo apt install -y $NEED || die "could not install:$NEED"
    source /opt/ros/humble/setup.bash
    ok "installed the missing pieces"
else
    ok "colcon, cmake, rviz2 and the state publishers are all present"
fi

step "5c. MuJoCo (the simulated arm for the MuJoCo and torque loops)"
#-----------------------------------------------------------------------
sudo apt install -y -qq python3-pip >/dev/null || die "could not install python3-pip"
if python3 -c "import mujoco" 2>/dev/null; then
    ok "MuJoCo already installed"
else
    for try in 1 2 3; do
        python3 -m pip install --user --default-timeout=1000 --retries 10 mujoco && break
        echo "  download interrupted -- trying again ($try of 3)"
    done
    python3 -c "import mujoco" 2>/dev/null && ok "MuJoCo installed" \
        || die "MuJoCo did not install (slow internet?) -- run this script again"
fi

#-----------------------------------------------------------------------
step "6. Copy the package into a workspace"
#-----------------------------------------------------------------------
if [ ! -d "$WIN_PKG" ]; then
    bad "could not find the package on the Windows drive at:"
    echo "    $WIN_PKG"
    echo "  Check the path, or copy the folder in by hand, then re-run."
    exit 1
fi
mkdir -p "$WS/src"
rm -rf "$WS/src/kuka_iiwa14_description"
cp -r "$WIN_PKG" "$WS/src/"
# Windows copies lose the executable bit, and the node will not run without it
chmod +x "$WS/src/kuka_iiwa14_description/scripts/joint_sweep.py"
# strip Windows line endings, which break python shebangs
if command -v dos2unix >/dev/null 2>&1; then
    dos2unix -q "$WS/src/kuka_iiwa14_description/scripts/joint_sweep.py" 2>/dev/null
else
    sed -i 's/\r$//' "$WS/src/kuka_iiwa14_description/scripts/joint_sweep.py"
fi
N=$(find "$WS/src/kuka_iiwa14_description" -type f | wc -l)
ok "copied $N files to $WS/src/kuka_iiwa14_description"

#-----------------------------------------------------------------------
step "7. Build"
#-----------------------------------------------------------------------
cd "$WS" || die "cannot cd to $WS"
colcon build --packages-select kuka_iiwa14_description || die "colcon build failed"
ok "build finished"

if ! grep -q "source $WS/install/setup.bash" "$HOME/.bashrc" 2>/dev/null; then
    echo "source $WS/install/setup.bash" >> "$HOME/.bashrc"
    ok "workspace added to ~/.bashrc"
fi
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

#-----------------------------------------------------------------------
step "8. Verify"
#-----------------------------------------------------------------------
if ros2 pkg list 2>/dev/null | grep -q kuka_iiwa14_description; then
    ok "ros2 can see the package"
else
    bad "ros2 pkg list does not show kuka_iiwa14_description"
fi

SHARE=$(ros2 pkg prefix kuka_iiwa14_description 2>/dev/null)/share/kuka_iiwa14_description
for f in urdf/kuka_iiwa14.urdf rviz/view.rviz launch/display.launch.py launch/demo.launch.py; do
    if [ -f "$SHARE/$f" ]; then ok "installed: $f"; else bad "missing: $f"; fi
done
NM=$(ls "$SHARE/meshes"/*.stl 2>/dev/null | wc -l)
[ "$NM" -eq 9 ] && ok "installed: 9 meshes" || bad "meshes installed: $NM of 9"

echo
step "Done"
cat <<'EOF'
  Open a NEW Ubuntu terminal (so ~/.bashrc runs) and try:

      ros2 launch kuka_iiwa14_description display.launch.py

  That gives RViz plus a slider per joint.

      ros2 launch kuka_iiwa14_description demo.launch.py

  That animates the arm automatically, no sliders.

  Check the topic by hand:

      ros2 topic echo /joint_states
      ros2 topic hz /joint_states
      ros2 pkg prefix kuka_iiwa14_description

  If RViz opens but is black or nothing appears, the graphics side of WSL
  needs attention rather than ROS 2 -- try:

      sudo apt install -y x11-apps && xeyes

  If xeyes does not appear either, WSL has no display. Run
  `wsl --update` in Windows PowerShell, restart WSL, and try again.
EOF
