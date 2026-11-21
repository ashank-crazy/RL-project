#!/usr/bin/env bash
# One-time setup of a freshly flashed TurtleBot3 Raspberry Pi 4 for ROS 2 Humble.
# Follows the ROBOTIS e-Manual "SBC Setup" (Humble, manual install), plus what our robot server needs.
#
# Prerequisite: Ubuntu Server 22.04 LTS (64-bit) flashed with Raspberry Pi Imager (Wi-Fi + SSH set there).
# Run ON THE ROBOT as the normal user; it calls sudo itself:
#   bash setup_sbc_humble.sh --lds LDS-02 --domain 43
#
# Options:
#   --lds LDS-01|LDS-02|LDS-03   lidar model (printed on the lidar). Required.
#   --domain N                   ROS_DOMAIN_ID (default 43). Must differ from other groups' robots on the same Wi-Fi.
#   --no-localhost-only          let DDS traffic leave the robot. Default keeps ROS on the robot only
#                                (ROS_LOCALHOST_ONLY=1): the robot server runs on the Pi, so nothing else needs it,
#                                and other groups' robots cannot see or drive ours.
#   --flash-opencr               also flash the OpenCR firmware (only if bringup cannot talk to the OpenCR board)
#
# Takes ~45 min on a Pi 4, most of it the colcon build. Safe to re-run. Reboot when it finishes.
set -euo pipefail

LDS=""
DOMAIN=43
LOCALHOST_ONLY=1
FLASH_OPENCR=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --lds) LDS="$2"; shift 2 ;;
    --domain) DOMAIN="$2"; shift 2 ;;
    --no-localhost-only) LOCALHOST_ONLY=0; shift ;;
    --flash-opencr) FLASH_OPENCR=1; shift ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown option: $1"; exit 1 ;;
  esac
done
case "$LDS" in LDS-01|LDS-02|LDS-03) ;; *) echo "--lds must be LDS-01, LDS-02 or LDS-03"; exit 1 ;; esac

. /etc/os-release
[[ "$VERSION_CODENAME" == "jammy" ]] || { echo "expected Ubuntu 22.04 (jammy), found $VERSION_CODENAME"; exit 1; }
[[ "$(uname -m)" == "aarch64" ]] || { echo "expected a 64-bit OS (aarch64), found $(uname -m)"; exit 1; }

APT="sudo apt-get -y -o DPkg::Lock::Timeout=900"
WS="$HOME/turtlebot3_ws"
log() { echo; echo "=== $*"; }

# ---------------------------------------------------------------- everything that needs sudo comes first
log "system tweaks: no unattended upgrades, no sleep, no boot wait for network"
sudo tee /etc/apt/apt.conf.d/20auto-upgrades >/dev/null <<'EOF'
APT::Periodic::Update-Package-Lists "0";
APT::Periodic::Unattended-Upgrade "0";
EOF
sudo systemctl mask systemd-networkd-wait-online.service
sudo systemctl mask sleep.target suspend.target hibernate.target hybrid-sleep.target

log "base packages and locale"
$APT update
$APT install curl git software-properties-common locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe

log "ROS 2 apt source"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  [[ -n "$ver" ]] || { echo "could not look up the ros-apt-source release"; exit 1; }
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
$APT update
# ROS docs: on a fresh 22.04, systemd/udev must be upgraded before installing ROS 2.
$APT upgrade

log "ROS 2 Humble base + TurtleBot3 dependencies"
$APT install ros-humble-ros-base ros-dev-tools \
  ros-humble-hls-lfcd-lds-driver ros-humble-turtlebot3-msgs ros-humble-dynamixel-sdk ros-humble-xacro \
  libudev-dev python3-numpy python3-yaml rsync tmux

log "TurtleBot3 sources (humble)"
mkdir -p "$WS/src"
clone() {  # clone <repo> <branch> [fallback branch...]; returns 1 if every branch fails
  local repo="$1" dir="$WS/src/$1"
  shift
  if [[ -d "$dir/.git" ]]; then echo "already have $dir"; return 0; fi
  for b in "$@"; do
    if git clone --depth 1 -b "$b" "https://github.com/ROBOTIS-GIT/$repo.git" "$dir"; then return 0; fi
  done
  echo "WARNING: could not clone $repo"
  return 1
}
clone turtlebot3 humble humble-devel || exit 1
clone ld08_driver humble ros2-devel || [[ "$LDS" != "LDS-02" ]] || exit 1
clone coin_d4_driver humble main || [[ "$LDS" != "LDS-03" ]] || exit 1
rm -rf "$WS/src/turtlebot3/turtlebot3_cartographer" "$WS/src/turtlebot3/turtlebot3_navigation2"

log "rosdep"
[[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || sudo rosdep init
rosdep update --rosdistro humble
set +u; source /opt/ros/humble/setup.bash; set -u
rosdep install --from-paths "$WS/src" --ignore-src -y -r --rosdistro humble || true

log "OpenCR / lidar device access"
UDEV_RULE="$WS/src/turtlebot3/turtlebot3_bringup/script/99-turtlebot3-cdc.rules"
if [[ -f "$UDEV_RULE" ]]; then
  sudo cp "$UDEV_RULE" /etc/udev/rules.d/
  sudo udevadm control --reload-rules
  sudo udevadm trigger
else
  echo "WARNING: $UDEV_RULE not found; copy 99-turtlebot3-cdc.rules from the turtlebot3_bringup share dir by hand"
fi
sudo usermod -aG dialout "$USER"

if [[ "$FLASH_OPENCR" == 1 ]]; then
  log "flashing OpenCR firmware (waffle model covers Waffle Pi)"
  sudo dpkg --add-architecture armhf
  $APT update
  $APT install libc6:armhf
  tmp=$(mktemp -d)
  curl -fsSL -o "$tmp/opencr_update.tar.bz2" \
    https://github.com/ROBOTIS-GIT/OpenCR-Binaries/raw/master/turtlebot3/ROS2/latest/opencr_update.tar.bz2
  tar -xjf "$tmp/opencr_update.tar.bz2" -C "$tmp"
  (cd "$tmp/opencr_update" && ./update.sh /dev/ttyACM0 waffle.opencr)
fi

# ---------------------------------------------------------------- no sudo from here on
log "environment in ~/.bashrc"
sed -i '/#TB3RL$/d' ~/.bashrc
cat >> ~/.bashrc <<EOF
source /opt/ros/humble/setup.bash #TB3RL
[ -f $WS/install/setup.bash ] && source $WS/install/setup.bash #TB3RL
export ROS_DOMAIN_ID=$DOMAIN #TB3RL
export ROS_LOCALHOST_ONLY=$LOCALHOST_ONLY #TB3RL
export TURTLEBOT3_MODEL=waffle_pi #TB3RL
export LDS_MODEL=$LDS #TB3RL
EOF

log "building $WS (slow on a Pi 4: 20-40 min)"
cd "$WS"
colcon build --symlink-install --parallel-workers 1

log "done"
echo "Devices now:"; ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "  (no OpenCR / lidar USB devices seen)"
echo
echo "Reboot (sudo reboot), log in again, then:"
echo "  ros2 launch turtlebot3_bringup robot.launch.py"
