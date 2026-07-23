#include <ros/ros.h>
#include <std_msgs/String.h>

// 回调函数：收到消息后会自动调用
// 参数就是收到的消息
void chatterCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("我收到了: [%s]", msg->data.c_str());
}

int main(int argc, char **argv)
{
    // 1. 初始化节点，名字要和发布者不同
    ros::init(argc, argv, "my_hello_subscriber");

    // 2. 创建节点句柄
    ros::NodeHandle nh;

    // 3. 订阅话题，消息类型要和发布者一致
    //    参数：话题名、队列长度、回调函数
    ros::Subscriber sub = nh.subscribe("/hello_topic", 10, chatterCallback);

    // 4. 进入循环，一直等待消息
    ros::spin();

    return 0;
}