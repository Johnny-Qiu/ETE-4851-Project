#!/usr/bin/env bash
# Only the NEW distro is authorized. Never run against the Jazzy fallback.
set -euo pipefail
# Hosts: the WSL2 distro AGV-Lyrical (Johnny's PC, default), or a dedicated Ubuntu 26.04 Linux VM (e.g. UTM on an
# Apple-silicon Mac) when AGV_LYRICAL_VM=1 is set explicitly. Never run against the Jazzy fallback or a shared machine.
if [ "${AGV_LYRICAL_VM:-}" = 1 ]; then
  ! grep -qi microsoft /proc/version || { echo 'AGV_LYRICAL_VM=1 is for a non-WSL Linux VM'; exit 2; }
else
  test "${WSL_DISTRO_NAME:-}" = AGV-Lyrical || { echo 'Requires separate AGV-Lyrical distro (or AGV_LYRICAL_VM=1 in a dedicated Linux VM)'; exit 2; }
  case "$(uname -r)" in *microsoft-standard*WSL2*) ;; *) echo 'WSL 2 required: enable firmware virtualization/Virtual Machine Platform, then convert ONLY AGV-Lyrical'; exit 2;; esac
fi
test "$(id -u)" = 0
. /etc/os-release
test "$ID" = ubuntu && test "$VERSION_ID" = 26.04 && test "$VERSION_CODENAME" = resolute
case "$(dpkg --print-architecture)" in amd64|arm64) ;; *) echo "Unsupported architecture"; exit 2;; esac
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends curl ca-certificates gnupg locales software-properties-common
locale-gen en_US.UTF-8
update-locale LANG=en_US.UTF-8
export LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8
add-apt-repository -y universe
curl --fail --location --retry 3 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest -o /tmp/agv-ros-apt-release.json
python3 - <<'PY'
import json
from urllib.request import urlretrieve
data=json.load(open('/tmp/agv-ros-apt-release.json'))
asset=next(a for a in data['assets'] if a['name'].startswith('ros2-apt-source_') and a['name'].endswith('.resolute_all.deb'))
urlretrieve(asset['browser_download_url'],'/tmp/agv-ros2-apt-source.deb')
print('ROS repository bootstrap:',data['tag_name'],asset['name'])
PY
dpkg -i /tmp/agv-ros2-apt-source.deb
apt-get update
apt-get install -y --no-install-recommends \
  ros-lyrical-ros-base ros-lyrical-nav2-bringup ros-lyrical-nav2-mppi-controller \
  ros-lyrical-robot-state-publisher ros-lyrical-rmw-cyclonedds-cpp ros-dev-tools \
  python3-venv python3-pip python3-yaml python3-numpy python3-scipy python3-trimesh \
  python3-pil python3-zmq python3-pytest
python3 -m venv --system-site-packages /opt/agv-lyrical-venv
/opt/agv-lyrical-venv/bin/pip install coppeliasim-zmqremoteapi-client cbor2
mkdir -p /opt/agv-lyrical
dpkg-query -W '-f=${Package}\t${Version}\n' 'ros-lyrical-*' > /opt/agv-lyrical/package-versions.tsv
cat > /opt/agv-lyrical/environment.bash <<'ENV'
source /opt/ros/lyrical/setup.bash
source /opt/agv-lyrical-venv/bin/activate
export ROS_DOMAIN_ID=86
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1
export ROS2CLI_NO_DAEMON=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PYTHONUNBUFFERED=1
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):${PYTHONPATH:-}"
ENV
printf 'Installed new AGV-Lyrical environment; Jazzy distro not accessed.\n'
