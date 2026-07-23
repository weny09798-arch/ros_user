/**
 * simple_takeoff_node.cpp
 *
 * Minimal offboard takeoff:
 *   connect -> stream current-altitude setpoints -> arm + OFFBOARD
 *   -> brief ground idle -> slow climb to 1.2 m -> hover
 *
 * Usage:
 *   rosrun simple_takeoff simple_takeoff_node
 */

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>

namespace
{
mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;
bool pose_ok = false;

void stateCb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    current_pose = *msg;
    pose_ok = true;
}
}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "simple_takeoff");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    double target_z = 1.2;
    double climb_speed = 0.15;   // m/s — lower if motors spin up slowly
    double rate_hz = 20.0;
    double ground_idle_sec = 2.0;
    int pre_arm_setpoints = 100;

    pnh.param("target_z", target_z, target_z);
    pnh.param("climb_speed", climb_speed, climb_speed);
    pnh.param("rate_hz", rate_hz, rate_hz);
    pnh.param("ground_idle_sec", ground_idle_sec, ground_idle_sec);
    pnh.param("pre_arm_setpoints", pre_arm_setpoints, pre_arm_setpoints);

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>(
        "/mavros/state", 10, stateCb);
    ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        "/mavros/local_position/pose", 10, poseCb);
    ros::Publisher sp_pub = nh.advertise<geometry_msgs::PoseStamped>(
        "/mavros/setpoint_position/local", 10);
    ros::ServiceClient arm_cli =
        nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::ServiceClient mode_cli =
        nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");

    ros::Rate rate(rate_hz);

    ROS_INFO("Waiting for MAVROS connection...");
    while (ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("MAVROS connected.");

    ROS_INFO("Waiting for local position...");
    while (ros::ok() && !pose_ok)
    {
        ros::spinOnce();
        rate.sleep();
    }

    const double x0 = current_pose.pose.position.x;
    const double y0 = current_pose.pose.position.y;
    double z = current_pose.pose.position.z;

    ROS_INFO("Home pose: x=%.2f y=%.2f z=%.2f", x0, y0, z);

    geometry_msgs::PoseStamped sp;
    sp.header.frame_id = "map";
    sp.pose.orientation = current_pose.pose.orientation;
    sp.pose.position.x = x0;
    sp.pose.position.y = y0;
    sp.pose.position.z = z;

    ROS_INFO("Streaming %d setpoints at current altitude...", pre_arm_setpoints);
    for (int i = 0; ros::ok() && i < pre_arm_setpoints; ++i)
    {
        sp.header.stamp = ros::Time::now();
        sp_pub.publish(sp);
        ros::spinOnce();
        rate.sleep();
    }

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    mavros_msgs::SetMode offb;
    offb.request.custom_mode = "OFFBOARD";
    ros::Time last_request = ros::Time::now();

    ROS_INFO("Requesting ARM + OFFBOARD (retrying while streaming setpoints)...");
    while (ros::ok() &&
           !(current_state.armed && current_state.mode == "OFFBOARD"))
    {
        sp.header.stamp = ros::Time::now();
        sp_pub.publish(sp);

        if (current_state.mode != "OFFBOARD" &&
            (ros::Time::now() - last_request > ros::Duration(1.0)))
        {
            if (mode_cli.call(offb) && offb.response.mode_sent)
                ROS_INFO("OFFBOARD enable sent");
            last_request = ros::Time::now();
        }
        else if (!current_state.armed &&
                 (ros::Time::now() - last_request > ros::Duration(1.0)))
        {
            if (arm_cli.call(arm_cmd) && arm_cmd.response.success)
                ROS_INFO("Arm command successful");
            last_request = ros::Time::now();
        }

        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Armed and in OFFBOARD. Ground idle %.1f s for motors...",
             ground_idle_sec);

    ros::Time idle_start = ros::Time::now();
    while (ros::ok() &&
           (ros::Time::now() - idle_start).toSec() < ground_idle_sec)
    {
        sp.header.stamp = ros::Time::now();
        sp_pub.publish(sp);
        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("Climbing to %.2f m at %.2f m/s", target_z, climb_speed);
    const double dz = climb_speed / rate_hz;

    while (ros::ok())
    {
        if (z < target_z)
        {
            z += dz;
            if (z > target_z)
                z = target_z;
        }

        sp.pose.position.x = x0;
        sp.pose.position.y = y0;
        sp.pose.position.z = z;
        sp.header.stamp = ros::Time::now();
        sp_pub.publish(sp);

        if (current_state.mode != "OFFBOARD")
        {
            ROS_WARN_THROTTLE(5.0,
                "OFFBOARD lost (mode=%s). Still sending setpoints...",
                current_state.mode.c_str());
        }

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
