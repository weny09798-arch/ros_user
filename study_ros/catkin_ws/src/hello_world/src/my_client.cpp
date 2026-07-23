#include <ros/ros.h>
#include "hello_world/a_add_b.h"
#include <cstdlib>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "my_client");
    ros::NodeHandle nh;

    // 等待服务 "add_b" 可用
    ros::service::waitForService("add_b");
    ROS_INFO("Service 'add_b' is ready!");

    // 创建一个服务客户端，连接到 "add_b" 服务
    ros::ServiceClient client = nh.serviceClient<hello_world::a_add_b>("add_b");

    // 创建服务请求消息
    hello_world::a_add_b srv;
    nh.param<int>("a", srv.request.a, 0);
    nh.param<int>("b", srv.request.b, 0);

    ROS_INFO("Client sending request: a = %d, b = %d", srv.request.a, srv.request.b);

    // 调用服务
    if (client.call(srv))
    {
        ROS_INFO("Client received response: %d", srv.response.sum);
    }
    else
    {
        ROS_ERROR("Failed to call service add_b");
        return 1;
    }

    return 0;
}
