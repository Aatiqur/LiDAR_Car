#!/usr/bin/env bash
# Deploy updated Paper Lab & bridge telemetry code to shourv-pi safely.
# Preserves existing ~/paper_data/trials* and creates *.bak_pre_ral backups on first run.
set -euo pipefail

PI_HOST="${1:-10.247.160.182}"
PI_USER="${PI_USER:-shourv}"
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RB="$REPO_ROOT/raspi_backup"

echo "Deploying from $RB to ${PI_USER}@${PI_HOST} ..."

ssh -o ConnectTimeout=8 "${PI_USER}@${PI_HOST}" 'bash -s' <<'EOF'
set -euo pipefail
mkdir -p ~/paper_data ~/robot_web
for f in \
  ~/robot_web/lab_server.py \
  ~/robot_web/paper_lab.html \
  ~/ros2_ws/src/esp32_ros_bridge/esp32_ros_bridge/bridge_node.py; do
  if [ -f "$f" ] && [ ! -f "${f}.bak_pre_ral" ]; then
    cp -a "$f" "${f}.bak_pre_ral"
    echo "Backed up $f -> ${f}.bak_pre_ral"
  fi
done
EOF

scp -O \
  "$RB/robot_web/paper_recorder.py" \
  "$RB/robot_web/lab_server.py" \
  "$RB/robot_web/paper_lab.html" \
  "${PI_USER}@${PI_HOST}:~/robot_web/"

scp -O \
  "$RB/ros2_ws/src/esp32_ros_bridge/esp32_ros_bridge/bridge_node.py" \
  "${PI_USER}@${PI_HOST}:~/ros2_ws/src/esp32_ros_bridge/esp32_ros_bridge/bridge_node.py"

scp -O \
  "$RB/paper_data/README.md" \
  "${PI_USER}@${PI_HOST}:~/paper_data/README.md"

ssh "${PI_USER}@${PI_HOST}" 'bash -lc "
set -euo pipefail
python3 -m py_compile \
  ~/robot_web/paper_recorder.py \
  ~/robot_web/lab_server.py \
  ~/ros2_ws/src/esp32_ros_bridge/esp32_ros_bridge/bridge_node.py
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select esp32_ros_bridge
echo DEPLOY_AND_BUILD_OK
"'
