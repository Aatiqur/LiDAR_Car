#!/bin/bash
# Starts the live SLAM + Autopilot + Manual Control web server on port 8080.
set -e

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

L=~/claude_logs
mkdir -p "$L" ~/maps

# Stop any previous Nav2 / web servers that would conflict with SLAM or port 8080
PAT="[r]obot_map_server|[l]ab_server|[s]lam_live_server|[o]nline_async_launch|[a]sync_slam_toolbox"
for p in $(pgrep -f "$PAT"); do
  kill -TERM "$p" 2>/dev/null || true
done
sleep 1
for p in $(pgrep -f "$PAT"); do
  kill -KILL "$p" 2>/dev/null || true
done
if [ -x "$L/stop_nav.sh" ]; then
  "$L/stop_nav.sh" >/dev/null 2>&1 || true
fi
sleep 1

pgrep -f "[b]ridge_node" >/dev/null || {
  setsid nohup ros2 run esp32_ros_bridge bridge_node > "$L/bridge.log" 2>&1 < /dev/null &
}
pgrep -f "[r]plidar_composition" >/dev/null || {
  setsid nohup ros2 run rplidar_ros rplidar_composition --ros-args \
    -p serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 \
    -p serial_baudrate:=115200 \
    -p frame_id:=laser \
    -p angle_compensate:=true > "$L/lidar.log" 2>&1 < /dev/null &
}
pgrep -f "[t]f_node" >/dev/null || {
  setsid nohup ros2 run odom_tf_broadcaster tf_node > "$L/odomtf.log" 2>&1 < /dev/null &
}
pgrep -f "[s]tatic_transform_publisher.*laser" >/dev/null || {
  setsid nohup ros2 run tf2_ros static_transform_publisher \
    --x 0.10 --y 0.00 --z 0.08 --roll 0 --pitch 0 --yaw 3.14159265 \
    --frame-id base_link --child-frame-id laser > "$L/lasertf.log" 2>&1 < /dev/null &
}

setsid nohup ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/home/shourv/ros2_ws/config/slam.yaml \
  use_sim_time:=false > "$L/slam_live.log" 2>&1 < /dev/null &

setsid nohup python3 -u ~/robot_web/slam_live_server.py > "$L/slam_web.log" 2>&1 < /dev/null &
disown -a

sleep 3
IP=$(hostname -I | awk '{print $1}')
echo "Live SLAM Web UI running at:"
echo "  http://shourv-pi.local:${ROBOT_WEB_PORT:-8080}"
echo "  http://${IP}:${ROBOT_WEB_PORT:-8080}"
