#!/bin/bash

# ============================================================
# start_offboard.sh - One-click start script for offboard hover
# ============================================================
# Usage:
#   ./start_offboard.sh
# ============================================================

echo "=========================================="
echo "  Offboard Hover Node - One Click Start"
echo "=========================================="

echo "[1/4] Sourcing ROS environment..."
source /opt/ros/melodic/setup.bash

echo "[2/4] uart_screen_cpp..."
rosrun uart_screen_cpp screen_receiver _serial_port:=/dev/ttyUSB0 _baudrate:=9600

echo "[3/4] Sourcing workspace..."
source /home/fly/user/game/offboard_ws/devel/setup.bash

echo "[4/4] Launching offboard_node..."
echo "=========================================="
roslaunch offboard_node offboard.launch
