/**
 * LoRa 接收航线: "63 54 ... 62 end"
 * 自定义消息 Path2D / Point2D 一次性发布
 * 话题: /planned_path
 *
 * 航线之后可再发起飞指令: "START"
 * 话题: /mission_command (std_msgs/String, data="START")
 *
 * 坐标: 63=(0,0), 上=+X, 左=+Y, 每格0.5m
 */

#include <ros/ros.h>
#include <serial/serial.h>
#include <std_msgs/String.h>
#include <uart_screen_cpp/Path2D.h>
#include <uart_screen_cpp/Point2D.h>

#include <cctype>
#include <sstream>
#include <string>
#include <vector>

const int COLS = 9;
const int ROWS = 7;
const double CELL = 0.5;

std::string toLower(std::string s)
{
    for (size_t i = 0; i < s.size(); ++i)
        s[i] = static_cast<char>(tolower(static_cast<unsigned char>(s[i])));
    return s;
}

bool idToXY(int id, double &x, double &y)
{
    if (id < 1 || id > COLS * ROWS)
        return false;

    int col = (id - 1) % COLS;
    int row = (id - 1) / COLS;

    x = ((ROWS - 1) - row) * CELL;  // 上 = +X
    y = ((COLS - 1) - col) * CELL;  // 左 = +Y
    return true;
}

void trim(std::string &s)
{
    size_t a = s.find_first_not_of("\r\n\t ");
    if (a == std::string::npos) { s.clear(); return; }
    size_t b = s.find_last_not_of("\r\n\t ");
    s = s.substr(a, b - a + 1);
}

bool parsePath(const std::string &text, uart_screen_cpp::Path2D &path_msg)
{
    path_msg.points.clear();
    std::stringstream ss(text);
    std::string token;
    bool got_end = false;

    while (ss >> token)
    {
        if (toLower(token) == "end")
        {
            got_end = true;
            break;
        }
        try
        {
            int id = std::stoi(token);
            double x, y;
            if (!idToXY(id, x, y))
            {
                ROS_WARN("非法格子编号: %d", id);
                return false;
            }

            uart_screen_cpp::Point2D p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            path_msg.points.push_back(p);
        }
        catch (...)
        {
            ROS_WARN("无法解析: %s", token.c_str());
            return false;
        }
    }

    if (!got_end || path_msg.points.empty())
    {
        ROS_WARN("路径无效(无end或为空)");
        return false;
    }
    return true;
}

// 在缓冲中查找独立 token "start"（前后为空白或串边界）
bool findStartToken(const std::string &lower, size_t &pos)
{
    const std::string key = "start";
    size_t from = 0;
    while ((pos = lower.find(key, from)) != std::string::npos)
    {
        const bool left_ok =
            (pos == 0) ||
            std::isspace(static_cast<unsigned char>(lower[pos - 1]));
        const size_t after = pos + key.size();
        const bool right_ok =
            (after >= lower.size()) ||
            std::isspace(static_cast<unsigned char>(lower[after]));
        if (left_ok && right_ok)
            return true;
        from = pos + 1;
    }
    return false;
}

int main(int argc, char **argv)
{
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "uart_path_receiver");
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");

    std::string serial_port = "/dev/ttyUSB0";
    int baudrate = 9600;

    nh_private.param<std::string>("serial_port", serial_port, serial_port);
    nh_private.param<int>("baudrate", baudrate, baudrate);

    serial::Serial ser;
    serial::Timeout timeout = serial::Timeout::simpleTimeout(100);

    try
    {
        ser.setPort(serial_port);
        ser.setBaudrate(baudrate);
        ser.setTimeout(timeout);
        ser.open();
    }
    catch (const std::exception &e)
    {
        ROS_ERROR("串口打开失败: %s", e.what());
        return -1;
    }

    if (!ser.isOpen())
    {
        ROS_ERROR("串口无法打开");
        return -1;
    }

    ROS_INFO("=== 航线接收节点启动 ===");
    ROS_INFO("串口: %s  波特率: %d", serial_port.c_str(), baudrate);
    ROS_INFO("坐标: 63=(0,0), 上=+X, 左=+Y");
    ROS_INFO("发布: /planned_path (uart_screen_cpp/Path2D)");
    ROS_INFO("发布: /mission_command (std_msgs/String)");
    ROS_INFO("等待: \"63 54 ... 62 end\"  然后 \"START\"");

    ros::Publisher path_pub =
        nh.advertise<uart_screen_cpp::Path2D>("/planned_path", 1, true);
    ros::Publisher cmd_pub =
        nh.advertise<std_msgs::String>("/mission_command", 1, true);

    std::string recv_buffer;
    ros::Rate loop_rate(100);

    while (ros::ok())
    {
        if (ser.available())
        {
            recv_buffer += ser.read(ser.available());
            ROS_INFO_THROTTLE(1.0, "[缓冲] %s", recv_buffer.c_str());

            // 1) 解析航线（以 end 结束）
            std::string lower = toLower(recv_buffer);
            size_t end_pos = lower.find("end");
            if (end_pos != std::string::npos)
            {
                std::string line = recv_buffer.substr(0, end_pos + 3);
                recv_buffer.erase(0, end_pos + 3);
                trim(line);

                while (!recv_buffer.empty() &&
                       (recv_buffer[0] == ' ' || recv_buffer[0] == '\r' ||
                        recv_buffer[0] == '\n' || recv_buffer[0] == '\t'))
                    recv_buffer.erase(0, 1);

                ROS_INFO("[原始航线] %s", line.c_str());

                uart_screen_cpp::Path2D path_msg;
                if (parsePath(line, path_msg))
                {
                    for (size_t i = 0; i < path_msg.points.size(); ++i)
                    {
                        ROS_INFO("[航点 %zu/%zu] x=%.2f y=%.2f",
                                 i + 1, path_msg.points.size(),
                                 path_msg.points[i].x, path_msg.points[i].y);
                    }

                    path_pub.publish(path_msg);
                    ROS_INFO("[完成] 一次性发布 %zu 个点", path_msg.points.size());
                }

                lower = toLower(recv_buffer);
            }

            // 2) 解析起飞指令 START（航线之后单独下发）
            size_t start_pos = 0;
            if (findStartToken(lower, start_pos))
            {
                recv_buffer.erase(start_pos, 5);  // "start" 长度
                while (!recv_buffer.empty() &&
                       (recv_buffer[0] == ' ' || recv_buffer[0] == '\r' ||
                        recv_buffer[0] == '\n' || recv_buffer[0] == '\t'))
                    recv_buffer.erase(0, 1);

                std_msgs::String cmd;
                cmd.data = "START";
                cmd_pub.publish(cmd);
                ROS_INFO("[起飞] 已发布 /mission_command = START");
            }

            if (recv_buffer.size() > 4096)
            {
                ROS_WARN("缓冲过大且无完整指令，清空");
                recv_buffer.clear();
            }
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    ser.close();
    return 0;
}
