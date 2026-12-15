#!/usr/bin/env bash
# Headless Gazebo + SLAM + Nav2 + RViz (noVNC :6080) + Foxglove (:8765).
# Kills leftover nodes from earlier launches so TF and Nav2 are not published twice.
pkill -9 -f "gzserver|gzclient|rviz2|slam_toolbox|bt_navigator|controller_server|planner_server|behavior_server|smoother_server|waypoint_follower|velocity_smoother|lifecycle_manager|robot_state_publisher|spawn_entity|auto_dock|foxglove_bridge|Xvfb|x11vnc|websockify|fluxbox|dobby_sim|ramu_sim" 2>/dev/null || true
sleep 3

export DISPLAY=:99
export LIBGL_ALWAYS_SOFTWARE=1
nohup Xvfb :99 -screen 0 1366x800x24 -ac +extension GLX +render -noreset > /tmp/xvfb.log 2>&1 < /dev/null &
sleep 1
nohup fluxbox > /tmp/fluxbox.log 2>&1 < /dev/null &
nohup x11vnc -display :99 -forever -nopw -shared -rfbport 5900 > /tmp/x11vnc.log 2>&1 < /dev/null &
nohup websockify --web=/usr/share/novnc/ 6080 localhost:5900 > /tmp/novnc.log 2>&1 < /dev/null &

source /opt/ros/humble/setup.bash
source ~/ramu_ws/install/setup.bash
ros2 daemon stop >/dev/null 2>&1 || true
sleep 1

nohup ros2 launch ramu_sim ramu_sim.launch.py gui:=false rviz:=true > /tmp/ramu_sim.log 2>&1 < /dev/null &
nohup ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 > /tmp/foxglove.log 2>&1 < /dev/null &
echo "RAMU_WEB_SIM_STARTED"
