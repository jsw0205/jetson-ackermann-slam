#!/bin/bash

SESSION="car"

tmux kill-session -t $SESSION 2>/dev/null

run_window() {
    local name="$1"
    local cmd="$2"

    tmux new-window -t $SESSION -n "$name"
    tmux send-keys -t $SESSION:"$name" "clear; echo '===== $name ====='; $cmd" C-m
}

tmux new-session -d -s $SESSION -n can

tmux send-keys -t $SESSION:can "
clear
echo '===== CAN + IMU LINK ====='

ip link set can0 down
ip link set can0 type can bitrate 500000
ip link set can0 up

rm -f /dev/HFRobotIMU
ln -s /dev/ttyUSB2 /dev/HFRobotIMU
chmod 666 /dev/HFRobotIMU

ip link show can0
ls -l /dev/HFRobotIMU
bash
" C-m

sleep 1

run_window "lidar" \
"ros2 run rplidar_ros rplidar_node --ros-args \
-p serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 \
-p serial_baudrate:=115200 \
-p frame_id:=laser \
-p inverted:=false \
-p angle_compensate:=true"

sleep 2

run_window "imu" \
"ros2 launch handsfree_ros2_imu hfi_a9.launch.py"

sleep 1

run_window "urdf" \
"ros2 run robot_state_publisher robot_state_publisher \
/root/ros2_ws/src/my_robot_description/urdf/robot.urdf"

sleep 1

run_window "odom" \
"python3 /root/ros2_ws/src/encoder_odom/encoder_odom_node.py"

sleep 2

run_window "amcl" \
"ros2 launch nav2_bringup localization_launch.py \
map:=/root/ros2_ws/map3.yaml \
use_sim_time:=false"

sleep 5

run_window "init_pose" \
"python3 /root/ros2_ws/src/set_initial_pose.py"

sleep 1

run_window "camera" \
"python3 /root/ros2_ws/lane_test/traffic_test.py"

sleep 1

run_window "stanley" \
"python3 /root/ros2_ws/src/waypoint_stanley_test.py"

tmux select-window -t $SESSION:can
tmux attach -t $SESSION