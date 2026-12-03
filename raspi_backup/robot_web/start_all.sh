#!/bin/bash
# Starts the robot stack and the control page. Usage: start_all.sh [x y yaw_rad]. Default pose is START.
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
L=~/claude_logs; C=~/ros2_ws/config; mkdir -p $L
X=${1:--0.59}; Y=${2:-0.35}; W=${3:--0.067}
P=$C/nav2_params_multi.yaml
export ROBOT_MAP=${ROBOT_MAP:-/home/shourv/maps/room_map_s308.yaml}
pgrep -f "[b]ridge_node" >/dev/null || { setsid nohup ros2 run esp32_ros_bridge bridge_node > $L/bridge.log 2>&1 < /dev/null & }
pgrep -f "[r]plidar_composition" >/dev/null || { setsid nohup ros2 run rplidar_ros rplidar_composition --ros-args -p serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 -p serial_baudrate:=115200 -p frame_id:=laser -p angle_compensate:=true > $L/lidar.log 2>&1 < /dev/null & }
pgrep -f "[t]f_node" >/dev/null || { setsid nohup ros2 run odom_tf_broadcaster tf_node > $L/odomtf.log 2>&1 < /dev/null & }
pgrep -f "[s]tatic_transform" >/dev/null || { setsid nohup ros2 run tf2_ros static_transform_publisher --x 0.10 --y 0.00 --z 0.08 --roll 0 --pitch 0 --yaw 3.14159265 --frame-id base_link --child-frame-id laser > $L/lasertf.log 2>&1 < /dev/null & }
disown -a
timeout 75 python3 -u $L/chk.py 2>&1 | tail -2
for p in $(pgrep -f "[r]obot_map_server|[l]ab_server|[s]lam_live_server|[o]nline_async_launch|[a]sync_slam_toolbox"); do kill -TERM $p 2>/dev/null || true; done
sleep 1
for p in $(pgrep -f "[r]obot_map_server|[l]ab_server|[s]lam_live_server|[o]nline_async_launch|[a]sync_slam_toolbox"); do kill -KILL $p 2>/dev/null || true; done
$L/stop_nav.sh
ros2 daemon stop >/dev/null 2>&1; sleep 1; ros2 daemon start >/dev/null 2>&1; sleep 1
setsid nohup ros2 launch nav2_bringup localization_launch.py map:=$ROBOT_MAP params_file:=$P use_sim_time:=false autostart:=true > $L/loc.log 2>&1 < /dev/null &
disown -a
for i in $(seq 1 15); do sleep 2; grep -a -q "Managed nodes are active" $L/loc.log && break; done
python3 -u $L/initpose.py $X $Y $W | tail -1
sleep 3
setsid nohup ros2 launch nav2_bringup navigation_launch.py params_file:=$P use_sim_time:=false autostart:=true > $L/nav2.log 2>&1 < /dev/null &
disown -a
for i in $(seq 1 25); do sleep 2; grep -a -q "Managed nodes are active" $L/nav2.log && break; done; echo nav_wait $((i*2))s
cd ~/robot_web; setsid nohup python3 -u lab_server.py > $L/web.log 2>&1 < /dev/null &
disown -a
sleep 5
curl -s --noproxy "*" -m 5 http://127.0.0.1:8080/state.json | python3 -c "import json,sys;d=json.load(sys.stdin);print('PAGE',d['state'],d['planner'],'sensors',d['sensors_ok'],'pose',[round(v,2) for v in d['pose']] if d['pose'] else None,'nav',d['details']['nav_ready'],'new',d['details']['new_count'])"
