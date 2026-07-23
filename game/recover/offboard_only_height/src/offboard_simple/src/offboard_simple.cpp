/**
 * offboard_simple.cpp - Simplest offboard hover at 1.2m
 *
 * No classes, no waypoints, no ground station.
 * Just: arm → OFFBOARD → smooth climb to 1.2m → hover.
 *
 * Usage:
 *   rosrun offboard_simple offboard_simple_node
 */

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>

// ============================================================
// Global state
// ============================================================
mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;
bool pose_received = false;

// ============================================================
// Callbacks
// ============================================================
void stateCb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    current_pose = *msg;
    pose_received = true;
}

// ============================================================
// Helper: publish setpoint
// ============================================================
void publishSetpoint(const ros::Publisher& pub,
                     const geometry_msgs::PoseStamped& msg)
{
    geometry_msgs::PoseStamped out = msg;
    out.header.stamp = ros::Time::now();
    // No frame_id set — let PX4 use its default local frame
    pub.publish(out);
}

// ============================================================
// Main
// ============================================================
int main(int argc, char** argv)
{
    ros::init(argc, argv, "offboard_simple");
    ros::NodeHandle nh;

    // ---- Publishers & Subscribers ----
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>(
        "/mavros/state", 10, stateCb);
    ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        "/mavros/local_position/pose", 10, poseCb);
    ros::Publisher setpoint_pub = nh.advertise<geometry_msgs::PoseStamped>(
        "/mavros/setpoint_position/local", 10);

    ros::ServiceClient arm_client = nh.serviceClient<mavros_msgs::CommandBool>(
        "/mavros/cmd/arming");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>(
        "/mavros/set_mode");

    // ---- Wait for MAVROS connection ----
    ROS_INFO("Waiting for MAVROS connection...");
    ros::Rate rate(20.0);
    while (ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("MAVROS connected!");

    // ---- Wait for position estimate ----
    ROS_INFO("Waiting for position estimate...");
    while (ros::ok() && !pose_received)
    {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Position received: x=%.2f y=%.2f z=%.2f",
             current_pose.pose.position.x,
             current_pose.pose.position.y,
             current_pose.pose.position.z);

    // ---- Build initial setpoint (current position & heading) ----
    // CRITICAL: use current orientation, NOT identity quaternion.
    // Identity (w=1) means yaw=0; if the vehicle's actual heading differs,
    // PX4 commands a large yaw on the ground -> asymmetric diagonal motor
    // spin-up (yaw torque saturation) -> tip-over / loss of control.
    geometry_msgs::PoseStamped setpoint;
    setpoint.pose.orientation = current_pose.pose.orientation;
    setpoint.pose.position.x = current_pose.pose.position.x;
    setpoint.pose.position.y = current_pose.pose.position.y;
    setpoint.pose.position.z = current_pose.pose.position.z;

    // ---- Send initial setpoints (required before arm/offboard) ----
    ROS_INFO("Sending initial setpoints...");
    for (int i = 0; i < 100; i++)
    {
        if (!ros::ok()) return 1;
        publishSetpoint(setpoint_pub, setpoint);
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Initial setpoints sent.");

    // ---- Arm ----
    ROS_INFO("Arming...");
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    if (!arm_client.call(arm_cmd) || !arm_cmd.response.success)
    {
        ROS_ERROR("Arm failed!");
        return 1;
    }
    ROS_INFO("Armed!");

    // ---- Wait after arm (keep sending setpoints) ----
    ROS_INFO("Waiting 1s before OFFBOARD...");
    ros::Time t_start = ros::Time::now();
    while (ros::ok() && (ros::Time::now() - t_start).toSec() < 1.0)
    {
        publishSetpoint(setpoint_pub, setpoint);
        ros::spinOnce();
        rate.sleep();
    }

    // ---- Set OFFBOARD mode ----
    ROS_INFO("Setting OFFBOARD mode...");
    mavros_msgs::SetMode mode_cmd;
    mode_cmd.request.custom_mode = "OFFBOARD";
    if (!set_mode_client.call(mode_cmd) || !mode_cmd.response.mode_sent)
    {
        ROS_ERROR("OFFBOARD mode failed!");
        return 1;
    }
    ROS_INFO("OFFBOARD mode set!");

    // ---- Smooth climb to 1.2m ----
    const double TARGET_Z = 1.2;
    const double CLIMB_SPEED = 0.3;  // m/s
    double locked_x = current_pose.pose.position.x;
    double locked_y = current_pose.pose.position.y;
    double start_z   = current_pose.pose.position.z;
    double current_z = start_z;

    ROS_INFO("Starting smooth climb to %.2f m at %.1f m/s...",
             TARGET_Z, CLIMB_SPEED);
    ROS_INFO("Locked XY: (%.2f, %.2f)", locked_x, locked_y);

    while (ros::ok())
    {
        // ---- Smooth climb ----
        if (current_z < TARGET_Z)
        {
            current_z += CLIMB_SPEED / 20.0;  // 0.3 m/s at 20 Hz
            if (current_z > TARGET_Z)
                current_z = TARGET_Z;
        }

        // Update and publish setpoint
        setpoint.pose.position.x = locked_x;
        setpoint.pose.position.y = locked_y;
        setpoint.pose.position.z = current_z;
        publishSetpoint(setpoint_pub, setpoint);

        // Print status every second
        static int print_counter = 0;
        if (++print_counter >= 20)
        {
            print_counter = 0;
            ROS_INFO("z_setpoint=%.2f  z_actual=%.2f",
                     current_z, current_pose.pose.position.z);
        }

        // Warn if OFFBOARD lost
        if (current_state.mode != "OFFBOARD")
        {
            ROS_WARN_THROTTLE(5.0,
                "OFFBOARD lost! Mode: %s",
                current_state.mode.c_str());
        }

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
