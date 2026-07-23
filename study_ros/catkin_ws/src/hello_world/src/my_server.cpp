#include <ros/ros.h>
#include "hello_world/a_add_b.h"

// 服务回调函数：接收请求，返回响应
bool AddB(hello_world::a_add_b::Request &req,
               hello_world::a_add_b::Response &res)
{
    // 执行加法运算
    res.sum = req.a + req.b;
    ROS_INFO("Server received request: a = %d, b = %d", req.a, req.b);
    ROS_INFO("Server response: %d", res.sum);
    return true;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "my_server");
    ros::NodeHandle nh;

    // 创建一个名为 "add_b" 的服务，注册回调函数 AddB
    ros::ServiceServer service = nh.advertiseService("add_b", AddB);
    ROS_INFO("Server is ready to perform addition...");
    ROS_INFO("Service name: add_b");

    ros::spin(); // 等待服务请求

    return 0;
}
