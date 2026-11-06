#!/usr/bin/env bash
# setup_wsl_humble.sh: one-time (and safe to re-run) setup of caven's WSL2 Ubuntu 22.04 for the
# Lite3 challenge. Run inside WSL, from anywhere:
#
#   bash tools/laptop/setup_wsl_humble.sh               # everything except the robot key copy
#   bash tools/laptop/setup_wsl_humble.sh --copy-key    # also install your SSH key on the group
#                                                       # computer (asks for its password once)
#   bash tools/laptop/setup_wsl_humble.sh --minimal     # ros-base instead of desktop (no RViz)
#   LITE3_SKIP_APT=1 bash tools/laptop/setup_wsl_humble.sh   # quick re-run: skip the apt step
#
# Windows side first (once, PowerShell as admin): tools/laptop/windows_setup.ps1
#
# What it does, skipping anything already done:
#   1. ROS 2 Humble apt repo + ros-humble-desktop, colcon, rosdep, Nav2 messages, tf2 tools,
#      teleop_twist_keyboard, tmux, rsync, ssh
#   2. copies this workspace into ~/lite3_ws (Linux filesystem: much faster than /mnt/c, and
#      keeps the scripts executable) unless it already lives on the Linux side
#   3. builds the messages + nodes on the laptop (with DEEP's transfer_interfaces), so RViz,
#      `ros2 topic echo /obstacles` and gait_check also work from the laptop
#   4. ~/.ssh/config entries `lite3` (RI_network, 192.168.10.84) and `lite3-hotspot`
#      (192.168.1.84) with connection sharing, plus an SSH key
#   5. a marked block in ~/.bashrc: ROS, ROS_DOMAIN_ID=14, CycloneDDS as the ROS middleware,
#      and shortcuts (see the end)
set -euo pipefail

GROUP=14
GROUP_IP_RI=192.168.10.84
GROUP_IP_HOTSPOT=192.168.1.84
SSH_USER=user
LAPTOP_WS="$HOME/lite3_ws"

COPY_KEY=0
PKG=ros-humble-desktop
for a in "$@"; do
  case "$a" in
    --copy-key) COPY_KEY=1 ;;
    --minimal) PKG=ros-humble-ros-base ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option $a"; exit 1 ;;
  esac
done

say() { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
SUDO=sudo; [[ $(id -u) == 0 ]] && SUDO=

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_WS="$(cd "$HERE/../.." && pwd)"

. /etc/os-release
[[ "${VERSION_CODENAME:-}" == jammy ]] || { echo "This is for Ubuntu 22.04 (jammy); found ${PRETTY_NAME:-unknown}. Humble needs 22.04."; exit 1; }
grep -qi microsoft /proc/version 2>/dev/null || echo "note: not running under WSL; continuing anyway"

# ------------------------------------------------------------------ 1. ROS 2 Humble
say "ROS 2 Humble"
if [[ "${LITE3_SKIP_APT:-0}" == 1 ]]; then
  echo "    LITE3_SKIP_APT=1: skipping apt installs"
else
if ! ls /etc/apt/sources.list.d/ 2>/dev/null | grep -q ros2; then
  $SUDO apt-get update -q
  $SUDO apt-get install -y -q software-properties-common curl locales
  $SUDO locale-gen en_US en_US.UTF-8 >/dev/null
  $SUDO update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
  $SUDO add-apt-repository -y universe >/dev/null
  # the official ros2-apt-source package (keeps the repo key up to date)
  V=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F'"' '{print $4}') || V=''
  if [[ -n "$V" ]]; then
    curl -fsSL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.jammy_all.deb" \
      && $SUDO dpkg -i /tmp/ros2-apt-source.deb || V=''
  fi
  if [[ -z "$V" ]]; then
    # fallback: the older key + list method
    $SUDO curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
      | $SUDO tee /etc/apt/sources.list.d/ros2.list >/dev/null
  fi
fi
$SUDO apt-get update -q
$SUDO apt-get install -y -q --no-install-recommends \
  "$PKG" ros-dev-tools python3-colcon-common-extensions python3-rosdep \
  ros-humble-nav2-msgs ros-humble-tf2-tools ros-humble-tf2-ros-py ros-humble-sensor-msgs-py \
  ros-humble-navigation2 ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
  ros-humble-teleop-twist-keyboard ros-humble-rmw-cyclonedds-cpp \
  python3-numpy python3-yaml python3-pytest tmux rsync openssh-client iputils-ping
[[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || $SUDO rosdep init >/dev/null 2>&1 || true
rosdep update >/dev/null 2>&1 || echo "    rosdep update failed (offline?); not needed for this workspace"
fi

[[ -f /opt/ros/humble/lib/librmw_cyclonedds_cpp.so ]] || \
  echo "    WARNING: CycloneDDS missing; run: sudo apt install ros-humble-rmw-cyclonedds-cpp"

# ------------------------------------------------------------------ 2. workspace on the Linux side
say "workspace"
case "$SRC_WS" in
  /mnt/*)
    if [[ ! -d "$LAPTOP_WS" ]]; then
      cp -r "$SRC_WS" "$LAPTOP_WS"
      echo "    copied $SRC_WS -> $LAPTOP_WS (work there from now on)"
    else
      echo "    $LAPTOP_WS already exists; not overwriting. Copy changes in yourself if needed."
    fi ;;
  *) LAPTOP_WS="$SRC_WS"; echo "    using $LAPTOP_WS" ;;
esac
chmod +x "$LAPTOP_WS"/tools/*.sh "$LAPTOP_WS"/tools/*.py "$LAPTOP_WS"/tools/laptop/*.sh 2>/dev/null || true

# ------------------------------------------------------------------ 3. build on the laptop
say "building on the laptop"
(
  set +u
  source /opt/ros/humble/setup.bash
  cd "$LAPTOP_WS"
  mkdir -p .laptop_src
  # DEEP's transfer_interfaces from test_support; never the nav2_msgs stand-in (apt has the real one)
  ln -sfn ../test_support/transfer_interfaces .laptop_src/transfer_interfaces
  colcon build --symlink-install --base-paths src .laptop_src \
    --packages-select transfer_interfaces lite3_obstacle_msgs lite3_obstacle_crossing lite3_crossing_sim \
    --event-handlers console_cohesion- 2>&1 | tail -n 4
)

# ------------------------------------------------------------------ 4. ssh
say "ssh"
mkdir -p ~/.ssh && chmod 700 ~/.ssh
[[ -f ~/.ssh/id_ed25519 ]] || ssh-keygen -t ed25519 -N '' -C "caven-laptop-g$GROUP" -f ~/.ssh/id_ed25519 -q
touch ~/.ssh/config && chmod 600 ~/.ssh/config
if ! grep -qE '^\s*Host\s+lite3(\s|$)' ~/.ssh/config; then
  cat >> ~/.ssh/config <<EOF

# Lite3 07, group $GROUP computer (added by setup_wsl_humble.sh)
Host lite3
  HostName $GROUP_IP_RI
  User $SSH_USER
Host lite3-hotspot
  HostName $GROUP_IP_HOTSPOT
  User $SSH_USER
Host lite3 lite3-hotspot
  ConnectTimeout 6
  ServerAliveInterval 5
  ControlMaster auto
  ControlPath ~/.ssh/cm-%r@%h:%p
  ControlPersist 10m
  # the containers get rebuilt between terms; don't block on a changed host key
  StrictHostKeyChecking accept-new
EOF
  echo "    added Host lite3 and lite3-hotspot to ~/.ssh/config"
fi
if [[ $COPY_KEY == 1 ]]; then
  echo "    installing your key on the group computer (enter its password once)"
  ssh-copy-id -i ~/.ssh/id_ed25519.pub lite3 || echo "    failed: on RI_network? try: ssh-copy-id lite3-hotspot"
fi

# ------------------------------------------------------------------ 5. ~/.bashrc
say "~/.bashrc"
BEGIN='# >>> lite3 challenge >>>'
END='# <<< lite3 challenge <<<'
touch ~/.bashrc
sed -i "/^$BEGIN\$/,/^$END\$/d" ~/.bashrc
cat >> ~/.bashrc <<EOF
$BEGIN
source /opt/ros/humble/setup.bash
[ -f $LAPTOP_WS/install/setup.bash ] && source $LAPTOP_WS/install/setup.bash
export ROS_DOMAIN_ID=$GROUP
# CycloneDDS: with the default Fast DDS, programs inside WSL2 (mirrored networking) may not
# find each other (seen 2026-11-06: a bag played but RViz and 'ros2 topic list' saw nothing).
# 'unset RMW_IMPLEMENTATION' in a terminal to go back to Fast DDS.
[ -f /opt/ros/humble/lib/librmw_cyclonedds_cpp.so ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export LITE3_HOST=lite3
export LITE3_WS_LOCAL=$LAPTOP_WS
alias lite3_ssh='ssh lite3'
alias lite3_deploy='bash $LAPTOP_WS/tools/deploy.sh'
alias lite3_check='python3 $LAPTOP_WS/tools/robot_check.py'
alias lite3_hotspot='export LITE3_HOST=lite3-hotspot; echo "using the robot hotspot (192.168.1.84)"'
alias lite3_lab='export LITE3_HOST=lite3; echo "using RI_network (192.168.10.84)"'
# mode switches straight from the laptop (same as the lab's lite3_auto / lite3_manual)
alias lite3_manual='ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716738, size: 0, type: 0}"'
alias lite3_auto='ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"'
alias lite3_teleop='ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.5'
$END
EOF
echo "    shortcuts: lite3_ssh lite3_deploy lite3_check lite3_hotspot lite3_lab lite3_auto lite3_manual lite3_teleop"

cat <<EOF

Done. Open a new WSL terminal (or: source ~/.bashrc), then:
  ping -c2 $GROUP_IP_RI                 # on RI_network
  lite3_ssh                              # should log in without a password after --copy-key
  cd $LAPTOP_WS && lite3_deploy --check  # copy, build and preflight on the robot
Switched Wi-Fi? Run 'wsl --shutdown' in Windows and reopen WSL first.
EOF
