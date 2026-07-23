#!/bin/bash
# 1. 加载系统自带的 ROS 环境（如 melodic 或 noetic）
source /opt/ros/melodic/setup.bash

# 2. 加载你自己编译的工作空间环境（如果没有可注释掉）
source /home/fly/user/study_ros/catkin_ws/devel/setup.bash

# 3. 运行你的 launch 文件（替换为你的包名和文件名）
roslaunch hello_world hello.launch
