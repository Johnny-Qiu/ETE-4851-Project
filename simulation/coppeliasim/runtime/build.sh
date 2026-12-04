#!/usr/bin/env bash
set -eo pipefail
# Hosts: the WSL2 distro AGV-Lyrical (Johnny's PC, default), or a dedicated Ubuntu 26.04 Linux VM (e.g. UTM on an
# Apple-silicon Mac) when AGV_LYRICAL_VM=1 is set explicitly. Never run against the Jazzy fallback or a shared machine.
if [ "${AGV_LYRICAL_VM:-}" = 1 ]; then
  ! grep -qi microsoft /proc/version || { echo 'AGV_LYRICAL_VM=1 is for a non-WSL Linux VM'; exit 2; }
else
  test "${WSL_DISTRO_NAME:-}" = AGV-Lyrical || exit 2
  case "$(uname -r)" in *microsoft-standard*WSL2*) ;; *) echo 'AGV-Lyrical needs WSL 2 first'; exit 2;; esac
fi
source /opt/agv-lyrical/environment.bash
# colcon/ros2 console scripts may have /usr/bin/python3 shebangs.
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):${PYTHONPATH:-}"
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$repo/ros2_ws"
colcon --log-base /opt/agv-lyrical/colcon-log build \
  --build-base /opt/agv-lyrical/build --install-base /opt/agv-lyrical/install \
  --packages-select robot_description robot_navigation --symlink-install \
  --event-handlers console_direct+
source /opt/agv-lyrical/install/setup.bash
python3 -m robot_navigation.pi_smoke versions
python3 -m robot_navigation.pi_smoke audit \
  --config-dir "$repo/ros2_ws/src/robot_navigation/config" \
  --geometry "$repo/johnny/config/robot_geometry.json" \
  --cad "$repo/ros2_ws/src/robot_description/meshes/cad_manifest.json" \
  --output /opt/agv-lyrical/audit
python3 -m robot_navigation.pi_smoke runtime --output /opt/agv-lyrical/audit --seconds 20
