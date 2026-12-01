#!/usr/bin/env bash
set -eo pipefail
test "${WSL_DISTRO_NAME:-}" = AGV-Lyrical || exit 2
case "$(uname -r)" in *microsoft-standard*WSL2*) ;; *) echo 'AGV-Lyrical needs WSL 2 first'; exit 2;; esac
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
