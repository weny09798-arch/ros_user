/**
 * LoRa 接收地面站高度并发布
 * 报文格式: ALT,1.2
 * 或以换行结束的一行: ALT,1.2\n
 * 发布: /ground_altitude  (std_msgs/Float64)
 */

#include <ros/ros.h>
#include <serial/serial.h>
#include <std_msgs/Float64.h>
#include <sstream>
#include <string>

void trim(std::string &s)
{
  size_t a = s.find_first_not_of("\r\n\t ");
  if (a == std::string::npos) { s.clear(); return; }
  size_t b = s.find_last_not_of("\r\n\t ");
  s = s.substr(a, b - a + 1);
}

bool parseAlt(const std::string &line, double &alt)
{
  // 支持: ALT,1.2  或  alt,1.2
  if (line.size() < 5)
    return false;

  std::string upper = line;
  for (size_t i = 0; i < upper.size(); ++i)
  {
    if (upper[i] >= 'a' && upper[i] <= 'z')
      upper[i] = upper[i] - 'a' + 'A';
  }

  if (upper.substr(0, 4) != "ALT,")
    return false;

  try
  {
    alt = std::stod(line.substr(4));
    return true;
  }
  catch (...)
  {
    return false;
  }
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "lora_altitude_receiver");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string serial_port = "/dev/ttyUSB0";
  int baudrate = 9600;

  pnh.param<std::string>("serial_port", serial_port, serial_port);
  pnh.param<int>("baudrate", baudrate, baudrate);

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

  ROS_INFO("=== LoRa高度接收节点 ===");
  ROS_INFO("串口: %s  波特率: %d", serial_port.c_str(), baudrate);
  ROS_INFO("等待格式: ALT,1.2");

  ros::Publisher alt_pub = nh.advertise<std_msgs::Float64>("/ground_altitude", 10);
  std::string buffer;
  ros::Rate rate(100);

  while (ros::ok())
  {
    if (ser.available())
    {
      buffer += ser.read(ser.available());

      // 按行解析（\n 或 \r）
      size_t pos;
      while ((pos = buffer.find_first_of("\r\n")) != std::string::npos)
      {
        std::string line = buffer.substr(0, pos);
        buffer.erase(0, pos + 1);
        trim(line);
        if (line.empty())
          continue;

        ROS_INFO("[原始] %s", line.c_str());

        double alt = 0.0;
        if (parseAlt(line, alt))
        {
          std_msgs::Float64 msg;
          msg.data = alt;
          alt_pub.publish(msg);
          ROS_INFO("[发布] /ground_altitude = %.3f m", alt);
        }
        else
        {
          ROS_WARN("无法解析高度, 需要 ALT,数字  例如 ALT,1.2");
        }
      }

      if (buffer.size() > 256)
        buffer.clear();
    }

    ros::spinOnce();
    rate.sleep();
  }

  ser.close();
  return 0;
}
