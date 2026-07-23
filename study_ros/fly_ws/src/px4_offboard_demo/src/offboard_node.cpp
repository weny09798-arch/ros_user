#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>

#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>

mavros_msgs::State current_state;

void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "offboard_node");
    ros::NodeHandle nh;

    ros::Subscriber state_sub =
        nh.subscribe<mavros_msgs::State>(
            "/mavros/state", 10, state_cb);

    ros::Publisher local_pos_pub =
        nh.advertise<geometry_msgs::PoseStamped>(
            "/mavros/setpoint_position/local", 10);

    ros::ServiceClient arming_client =
        nh.serviceClient<mavros_msgs::CommandBool>(
            "/mavros/cmd/arming");

    ros::ServiceClient set_mode_client =
        nh.serviceClient<mavros_msgs::SetMode>(
            "/mavros/set_mode");

    ros::Rate rate(20.0);

    ROS_INFO("Waiting for FCU connection...");

    while (ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("FCU Connected!");

    geometry_msgs::PoseStamped pose;
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.0;
    pose.pose.position.z = 1.0;

    // =========================
    // 1. 预热setpoint（必须）
    // =========================
    for (int i = 0; ros::ok() && i < 100; i++)
    {
        local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }

    ros::Time last_request = ros::Time::now();

    bool offboard_set = false;
    bool armed_set = false;

    while (ros::ok())
    {
        // =========================
        // 2. 切 OFFBOARD（只一次）
        // =========================
        if (!offboard_set &&
            current_state.mode != "OFFBOARD" &&
            (ros::Time::now() - last_request > ros::Duration(2.0)))
        {
            mavros_msgs::SetMode offb_set_mode;
            offb_set_mode.request.custom_mode = "OFFBOARD";

            if (set_mode_client.call(offb_set_mode) &&
                offb_set_mode.response.mode_sent)
            {
                ROS_INFO("OFFBOARD enabled");
                offboard_set = true;
            }

            last_request = ros::Time::now();
        }

        // =========================
        // 3. ARM（只一次）
        // =========================
        if (offboard_set &&
            !armed_set &&
            !current_state.armed &&
            (ros::Time::now() - last_request > ros::Duration(2.0)))
        {
            mavros_msgs::CommandBool arm_cmd;
            arm_cmd.request.value = true;

            if (arming_client.call(arm_cmd) &&
                arm_cmd.response.success)
            {
                ROS_INFO("Vehicle armed");
                armed_set = true;
            }
            else
            {
                ROS_WARN("ARM failed");
            }

            last_request = ros::Time::now();
        }

        // =========================
        // 4. 持续发送setpoint（核心）
        // =========================
        local_pos_pub.publish(pose);

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}