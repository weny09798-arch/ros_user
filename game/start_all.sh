#!/bin/bash
# ==============================================
# FAST-LIO + MAVROS + Bridge 一键启动脚本（独立终端版）
# ==============================================

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}  FAST-LIO 全套系统启动 (独立终端)${NC}"
echo -e "${BLUE}========================================${NC}"

# 加载环境
source /opt/ros/melodic/setup.bash
source /home/fly/user/game/mid-360/devel/setup.bash
source /home/fly/fast_lio_ws/devel/setup.bash
source /home/fly/user/game/fastlio_bridge_ws/devel/setup.bash

sleep 5

# ==============================================
wait_for_fastlio_ready() {
    echo -e "${YELLOW}⏳ 等待 FAST-LIO 输出有效数据...${NC}"
    
    local max_attempts=60
    local attempt=0
    local ready=0

    # 1. 等话题出现
    echo -n "  等待话题 /Odometry 出现..."
    while ! rostopic list 2>/dev/null | grep -q "/Odometry"; do
        sleep 0.5
        attempt=$((attempt+1))
        if [ $attempt -gt 10 ]; then
            echo -e " ${RED}超时！${NC}"
            return 1
        fi
    done
    echo -e " ${GREEN}已出现${NC}"

    # 2. 直接抓 pos_x，检查是否为有效数字
    attempt=0
    while [ $ready -eq 0 ] && [ $attempt -lt $max_attempts ]; do
        msg=$(rostopic echo /Odometry --noarr -n 1 2>/dev/null)
        pos_x=$(echo "$msg" | grep -A 3 "position:" | grep "x:" | head -1 | awk '{print $2}')
        
        # 判断 pos_x 是否是一个有效的数字（不为空，不为 nan）
        if [ -n "$pos_x" ] && [ "$pos_x" != "nan" ]; then
            ready=1
        else
            # 加个调试输出，让你看到它在等什么
            echo -n "."
        fi
        
        attempt=$((attempt+1))
        sleep 0.5
    done

    if [ $ready -eq 1 ]; then
        echo -e "\n${GREEN}✔ FAST-LIO 数据有效！pos_x = ${pos_x}${NC}"
        sleep 1
        return 0
    else
        echo -e "\n${RED}✗ FAST-LIO 超时未输出有效数据${NC}"
        return 1
    fi
}

# ==============================================
# 1. 启动 roscore（修正进程名判断）
# ==============================================
if ! pgrep -x "rosmaster" > /dev/null; then
    echo -e "${YELLOW}启动 roscore...${NC}"
    roscore &
    sleep 3
else
    echo -e "${GREEN}roscore 已运行${NC}"
fi

# ==============================================
# 2. 启动 MAVROS（独立终端）
# ==============================================
echo -e "${YELLOW}启动 MAVROS...${NC}"
gnome-terminal --tab --title="MAVROS" -- bash -c "
    source /opt/ros/melodic/setup.bash;
    roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0;
    exec bash
" &
sleep 6

# ==============================================
# 3. 启动 Livox MID360（独立终端）
# ==============================================
echo -e "${YELLOW}启动 Livox MID360...${NC}"
gnome-terminal --tab --title="Livox" -- bash -c "
    source /opt/ros/melodic/setup.bash;
    source /home/fly/user/game/mid-360/devel/setup.bash;
    roslaunch livox_ros_driver2 msg_MID360.launch xfer_format:=1;
    exec bash
" &
sleep 4

# ==============================================
# 4. 启动 FAST-LIO（独立终端）
# ==============================================
echo -e "${YELLOW}启动 FAST-LIO...${NC}"
gnome-terminal --tab --title="FAST-LIO" -- bash -c "
    source /opt/ros/melodic/setup.bash;
    source /home/fly/fast_lio_ws/devel/setup.bash;
    roslaunch fast_lio mapping_mid360.launch rviz:=false;
    exec bash
" &

# ==============================================
# 5. 【核心改动】主动等待有效数据，而不是睡死 8 秒
#    注意：这个等待发生在当前终端（主终端），
#    同时 FAST-LIO 的日志在它自己的独立终端里打印。
# ==============================================
if wait_for_fastlio_ready; then
    echo -e "${YELLOW}启动 Bridge 节点（独立终端）...${NC}"
    gnome-terminal --tab --title="Bridge" -- bash -c "
	sleep 10
        source /opt/ros/melodic/setup.bash;
        source /home/fly/user/game/fastlio_bridge_ws/devel/setup.bash;
        rosrun fastlio_bridge fastlio_bridge;
        exec bash
    " &
    sleep 3
else
    echo -e "${RED}由于 Fast-LIO 未就绪，Bridge 未启动，请排查硬件！${NC}"
    exit 1
fi

# ==============================================
# 6. 最终状态检查（在当前终端输出）
# ==============================================
echo -e "${YELLOW}========================================${NC}"
echo -e "${YELLOW}  最终系统状态检查${NC}"
echo -e "${YELLOW}========================================${NC}"

source /opt/ros/melodic/setup.bash
source /home/fly/user/game/fastlio_bridge_ws/devel/setup.bash

state=$(rostopic echo /mavros/state -n 1 2>/dev/null | grep "connected:" | tail -1 | awk '{print $2}')
if [ "$state" == "True" ]; then
    echo -e "MAVROS: ${GREEN}✔ 已连接 PX4${NC}"
else
    echo -e "MAVROS: ${RED}✗ 未连接 (检查串口)${NC}"
fi

bridge_check=$(rostopic echo /mavros/vision_pose/pose -n 1 2>/dev/null | grep "position:" | head -1)
if [ -n "$bridge_check" ]; then
    echo -e "Bridge:   ${GREEN}✔ 数据正常发布${NC}"
else
    echo -e "Bridge:   ${RED}✗ 无输出${NC}"
fi

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}  启动流程完成！${NC}"
echo -e "${GREEN}  注意：请确保飞机水平静置至少 15 秒再解锁起飞！${NC}"
echo -e "${GREEN}========================================${NC}"
