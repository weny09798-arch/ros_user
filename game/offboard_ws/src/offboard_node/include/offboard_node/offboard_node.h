/**
 * offboard_node.h - Offboard control node class declaration
 *
 * Controls UAV offboard hover at 1.2m with smooth climb.
 * Features:
 * - Locked XY at takeoff to prevent FAST-LIO drift feedback
 * - Smooth climb at configurable speed
 * - Safe handling of OFFBOARD mode loss (no auto-land)
 */

#ifndef OFFBOARD_NODE_H
#define OFFBOARD_NODE_H

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include "offboard_node/smooth_mover.h"
#include <std_msgs/String.h>
#include <uart_screen_cpp/Path2D.h>



class OffboardNode
{
public:
    OffboardNode();
    ~OffboardNode() = default;

    /** Main execution: runs the full offboard sequence */
    void run();

private:
    // ---- ROS handles ----
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber target_sub_;
    ros::Publisher  setpoint_pub_;
    ros::ServiceClient arm_client_;
    ros::ServiceClient set_mode_client_;
    // 成员变量（和 target_sub_ 放一起）
    ros::Subscriber path_sub_;
    ros::Subscriber mission_cmd_sub_;



    // ---- State ----
    mavros_msgs::State current_state_;
    geometry_msgs::PoseStamped current_pose_;
    bool pose_received_;

    // ---- Setpoint management ----
    SmoothMover mover_;
    geometry_msgs::PoseStamped setpoint_msg_;
    double current_setpoint_x_;
    double current_setpoint_y_;
    double current_setpoint_z_;

    // ---- Waypoint mission ----
    std::vector<uart_screen_cpp::Point2D> waypoints_;
    int current_waypoint_index_;
    bool mission_started_;
    bool mission_active_;
    double target_wp_x_;
    double target_wp_y_;

    // ---- Configuration ----
    const double TARGET_ALTITUDE_;
    const int    SETPOINT_RATE_;
    const double CLIMB_SPEED_;
    const int    PRE_ARM_SETPOINT_COUNT_;
    const double WAYPOINT_RADIUS_;
    const double WAYPOINT_HOLD_TIME_;

    // ---- Callbacks ----
    void stateCb(const mavros_msgs::State::ConstPtr& msg);
    void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void targetCb(const geometry_msgs::PoseStamped::ConstPtr& msg);
    // 回调声明
    void pathCb(const uart_screen_cpp::Path2D::ConstPtr& msg);
    void missionCmdCb(const std_msgs::String::ConstPtr& msg);

    // ---- Steps ----
    void waitForConnection();
    void waitForLocalPose();
    void sendInitSetpoints();
    bool arm();
    bool setOffboardMode();
    void hoverLoop();

    // ---- Helpers ----
    void publishSetpoint();
    bool callSetMode(const std::string& mode);
};

#endif // OFFBOARD_NODE_H
