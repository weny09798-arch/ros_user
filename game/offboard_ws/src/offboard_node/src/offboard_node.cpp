/**
 * offboard_node.cpp - Offboard control node implementation
 *
 * Controls UAV offboard hover at 1.2m with smooth climb.
 * Features:
 * - Locked XY at takeoff to prevent FAST-LIO drift feedback
 * - Smooth climb at configurable speed (0.3 m/s)
 * - Safe handling of OFFBOARD mode loss (no auto-land)
 *
 * Usage:
 *   rosrun offboard_node offboard_node
 */

#include "offboard_node/offboard_node.h"
#include <algorithm>
#include <cmath>

// ============================================================
// Constructor
// ============================================================
OffboardNode::OffboardNode()
    : pose_received_(false)
    , mover_(0.3, 20)  // speed=0.3m/s, rate=20Hz
    , current_setpoint_x_(0.0)
    , current_setpoint_y_(0.0)
    , current_setpoint_z_(0.0)
    , current_waypoint_index_(0)
    , mission_started_(false)
    , mission_active_(false)
    , target_wp_x_(0.0)
    , target_wp_y_(0.0)
    , TARGET_ALTITUDE_(1.2)
    , SETPOINT_RATE_(20)
    , CLIMB_SPEED_(0.3)
    , PRE_ARM_SETPOINT_COUNT_(100)
    , WAYPOINT_RADIUS_(0.1)
    , WAYPOINT_HOLD_TIME_(1.5)
{
    // Subscribers
    state_sub_ = nh_.subscribe<mavros_msgs::State>(
        "/mavros/state", 10, &OffboardNode::stateCb, this);
    pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(
        "/mavros/local_position/pose", 10, &OffboardNode::poseCb, this);
    target_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(
        "/target_position", 10, &OffboardNode::targetCb, this);

    // Subscribe to ground station data
    // 1. Path (waypoints)
    path_sub_ = nh_.subscribe<uart_screen_cpp::Path2D>(
        "/planned_path", 1, &OffboardNode::pathCb, this);
    
    // 2. Mission command
    mission_cmd_sub_ = nh_.subscribe<std_msgs::String>(
        "/mission_command", 1, &OffboardNode::missionCmdCb, this);

    // Publisher
    setpoint_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(
        "/mavros/setpoint_position/local", 10);

    // Service clients
    arm_client_ = nh_.serviceClient<mavros_msgs::CommandBool>(
        "/mavros/cmd/arming");
    set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>(
        "/mavros/set_mode");

    // Initialize setpoint message (orientation will be set from actual pose later)
    setpoint_msg_.pose.orientation.w = 1.0;
}

// ============================================================
// Callbacks
// ============================================================
void OffboardNode::stateCb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state_ = *msg;
}

void OffboardNode::poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    current_pose_ = *msg;
    pose_received_ = true;
}
// ============================================================
// Path callback: receive waypoints from ground station
// ============================================================
void OffboardNode::pathCb(const uart_screen_cpp::Path2D::ConstPtr& msg)
{
    // Prevent updating waypoints while mission is active
    if (mission_active_)
    {
        ROS_WARN("Mission in progress! Ignoring new waypoints. "
                 "Wait for mission to complete or send STOP first.");
        return;
    }

    waypoints_ = msg->points;
    current_waypoint_index_ = 0;
    ROS_INFO("Path received, %zu waypoints", waypoints_.size());
    for (size_t i = 0; i < waypoints_.size(); ++i)
    {
        ROS_INFO("  %zu: x=%.2f y=%.2f",
                 i + 1, waypoints_[i].x, waypoints_[i].y);
    }
}

// ============================================================
// Mission command callback: START to begin mission
// ============================================================
void OffboardNode::missionCmdCb(const std_msgs::String::ConstPtr& msg)
{
    if (msg->data == "START")
    {
        if (waypoints_.empty())
        {
            ROS_WARN("Received START but waypoint list is empty! Send waypoints first");
            return;
        }
        if (mission_started_ || mission_active_)
        {
            ROS_WARN("Mission already started or in progress! Ignoring duplicate START.");
            return;
        }
        mission_started_ = true;
        ROS_INFO("Received START, arming in 2 seconds...");
    }
}
// ============================================================
// Target callback: receive new target from target_publisher
// ============================================================
void OffboardNode::targetCb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
   mover_.setTarget(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    ROS_INFO("New target from ground station: (%.2f, %.2f, %.2f)",
             msg->pose.position.x, msg->pose.position.y, msg->pose.position.z); 
}

// ============================================================
// Helper: publish current setpoint
// ============================================================
void OffboardNode::publishSetpoint()
{
    setpoint_msg_.header.stamp = ros::Time::now();
    setpoint_msg_.header.frame_id = "map";
    setpoint_pub_.publish(setpoint_msg_);
}

// ============================================================
// Helper: call set_mode service
// ============================================================
bool OffboardNode::callSetMode(const std::string& mode)
{
    mavros_msgs::SetMode cmd;
    cmd.request.custom_mode = mode;
    if (set_mode_client_.call(cmd) && cmd.response.mode_sent)
    {
        ROS_INFO("Mode set to %s successfully.", mode.c_str());
        return true;
    }
    else
    {
        ROS_WARN("Failed to set mode to %s.", mode.c_str());
        return false;
    }
}

// ============================================================
// Step: wait for MAVROS connection
// ============================================================
void OffboardNode::waitForConnection()
{
    ROS_INFO("Waiting for MAVROS connection to FCU...");
    ros::Rate rate(SETPOINT_RATE_);
    while (ros::ok() && !current_state_.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("MAVROS connected to FCU!");
}

// ============================================================
// Step: wait for local position estimate
// ============================================================
void OffboardNode::waitForLocalPose()
{
    ROS_INFO("Waiting for local position estimate...");
    ros::Rate rate(SETPOINT_RATE_);
    while (ros::ok() && !pose_received_)
    {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Local position received: x=%.2f, y=%.2f, z=%.2f",
             current_pose_.pose.position.x,
             current_pose_.pose.position.y,
             current_pose_.pose.position.z);
}

// ============================================================
// Step: send initial setpoints (required before arming/offboard)
// ============================================================
void OffboardNode::sendInitSetpoints()
{
    ROS_INFO("Sending initial setpoints before arming...");

    ros::Rate rate(SETPOINT_RATE_);
    setpoint_msg_.pose.position.x = current_pose_.pose.position.x;
    setpoint_msg_.pose.position.y = current_pose_.pose.position.y;
    setpoint_msg_.pose.position.z = current_pose_.pose.position.z;
    // Use actual yaw from MAVROS local position to prevent sudden rotation
    setpoint_msg_.pose.orientation = current_pose_.pose.orientation;

    for (int i = 0; i < PRE_ARM_SETPOINT_COUNT_; i++)
    {
        if (!ros::ok())
            return;
        publishSetpoint();
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Initial setpoints sent.");
}

// ============================================================
// Step: arm the drone
// ============================================================
bool OffboardNode::arm()
{
    ROS_INFO("Attempting to arm...");

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    if (arm_client_.call(arm_cmd) && arm_cmd.response.success)
    {
        ROS_INFO("Arm command successful!");
        return true;
    }
    else
    {
        ROS_ERROR("Failed to arm. Exiting.");
        return false;
    }
}

// ============================================================
// Step: switch to OFFBOARD mode
// ============================================================
bool OffboardNode::setOffboardMode()
{
    ROS_INFO("Attempting to set OFFBOARD mode...");
    return callSetMode("OFFBOARD");
}

// ============================================================
// Step: hover loop with smooth climb + waypoint mission
// ============================================================
void OffboardNode::hoverLoop()
{
    // Lock XY at takeoff to prevent FAST-LIO drift feedback loop
    double locked_x = current_pose_.pose.position.x;
    double locked_y = current_pose_.pose.position.y;
    double start_z   = current_pose_.pose.position.z;

    // Initialize setpoint to current position
    current_setpoint_x_ = locked_x;
    current_setpoint_y_ = locked_y;
    current_setpoint_z_ = start_z;

    // Set target: locked XY, climb to TARGET_ALTITUDE
    mover_.reset(locked_x, locked_y, start_z);
    mover_.setTarget(locked_x, locked_y, TARGET_ALTITUDE_);

    ROS_INFO("Starting smooth climb to %.2f m at %.1f m/s...",
             TARGET_ALTITUDE_, CLIMB_SPEED_);
    ROS_INFO("Locked XY position: x=%.2f, y=%.2f", locked_x, locked_y);

    ros::Rate rate(SETPOINT_RATE_);

    // Waypoint overshoot compensation (tighter after altitude hold restored
    // horizontal tracking authority):
    // 1. Slow the moving position setpoint as the real aircraft approaches.
    // 2. Do not declare arrival until horizontal speed is also low.
    // 3. If real altitude drops, freeze XY and only recover Z.
    const double WAYPOINT_MAX_SPEED = 0.20;       // m/s
    const double WAYPOINT_MIN_SPEED = 0.04;       // m/s, prevents stalling
    const double WAYPOINT_SLOWDOWN_GAIN = 0.55;   // v_limit = gain * distance
    const double WAYPOINT_STOP_SPEED = 0.08;      // m/s
    const double WAYPOINT_STABLE_TIME = 0.40;     // seconds
    const double ALT_PAUSE_XY = 0.08;             // m, pause XY if |z_err| larger
    const double ALT_RESUME_XY = 0.05;            // m, hysteresis avoids chatter

    // Last waypoint is 0.5 m from (0,0). Moving 0.5 m toward origin while
    // descending 0.5 m gives a 45-degree return, ending at z=0.7 m.
    const double DIAGONAL_END_Z = TARGET_ALTITUDE_ - 0.5;
    const double LANDING_Z = 0.0;
    const double LANDING_XY_RADIUS = 0.10;
    const double LANDING_Z_RADIUS = 0.08;

    double filtered_vx = 0.0;
    double filtered_vy = 0.0;
    double last_pose_x = current_pose_.pose.position.x;
    double last_pose_y = current_pose_.pose.position.y;
    ros::Time last_velocity_time = ros::Time::now();
    ros::Time waypoint_stable_since(0);
    bool paused_for_altitude = false;
    bool returning_diagonal = false;
    bool landing_vertical = false;
    bool landing_complete = false;

    while (ros::ok())
    {
        // Estimate real horizontal velocity from local-position feedback.
        // Low-pass filtering avoids declaring a drifting/noisy pose as high speed.
        const ros::Time now = ros::Time::now();
        const double velocity_dt = (now - last_velocity_time).toSec();
        if (velocity_dt > 0.01)
        {
            const double measured_vx =
                (current_pose_.pose.position.x - last_pose_x) / velocity_dt;
            const double measured_vy =
                (current_pose_.pose.position.y - last_pose_y) / velocity_dt;
            const double alpha = 0.25;
            filtered_vx += alpha * (measured_vx - filtered_vx);
            filtered_vy += alpha * (measured_vy - filtered_vy);
            last_pose_x = current_pose_.pose.position.x;
            last_pose_y = current_pose_.pose.position.y;
            last_velocity_time = now;
        }

        // Snapshot used only by the mission-state logic below. The state can
        // change later in this iteration, so recompute it before mover update.
        const bool waypoint_phase_at_loop_start =
            mission_active_ && !returning_diagonal && !landing_vertical;

        // Real altitude error: used both to hold height and to gate XY motion.
        // Only enforced during normal waypoint flight, not during descent.
        const double real_z = current_pose_.pose.position.z;
        const double z_err = TARGET_ALTITUDE_ - real_z;
        const double abs_z_err = std::abs(z_err);
        const bool altitude_ok =
            !paused_for_altitude && abs_z_err <= ALT_PAUSE_XY;

        // ============================================================
        // Waypoint mission logic
        // ============================================================
        if (waypoint_phase_at_loop_start)
        {
            // Check if drone has reached current waypoint (using real position)
            double dx = current_pose_.pose.position.x - target_wp_x_;
            double dy = current_pose_.pose.position.y - target_wp_y_;
            double dist = std::sqrt(dx*dx + dy*dy);
            double horizontal_speed =
                std::sqrt(filtered_vx*filtered_vx + filtered_vy*filtered_vy);

            // Merely passing through the radius is not enough: the aircraft
            // must remain inside it at low speed, and altitude must be OK,
            // before the hold begins.
            if (altitude_ok &&
                dist < WAYPOINT_RADIUS_ &&
                horizontal_speed < WAYPOINT_STOP_SPEED)
            {
                if (waypoint_stable_since.isZero())
                    waypoint_stable_since = now;
            }
            else
            {
                waypoint_stable_since = ros::Time(0);
            }

            if (!waypoint_stable_since.isZero() &&
                (now - waypoint_stable_since).toSec() >= WAYPOINT_STABLE_TIME)
            {
                // Reached current waypoint!
                ROS_INFO("Reached waypoint %d/%zu (speed %.2f m/s), holding %.1f sec...",
                         current_waypoint_index_ + 1,
                         waypoints_.size(),
                         horizontal_speed,
                         WAYPOINT_HOLD_TIME_);

                // Hold position for WAYPOINT_HOLD_TIME_ seconds
                // (keep sending same setpoint during hold, Z pinned)
                ros::Time hold_start = ros::Time::now();
                while (ros::ok() && (ros::Time::now() - hold_start).toSec() < WAYPOINT_HOLD_TIME_)
                {
                    current_setpoint_z_ = TARGET_ALTITUDE_;
                    mover_.update(current_setpoint_x_, current_setpoint_y_, current_setpoint_z_);
                    current_setpoint_z_ = TARGET_ALTITUDE_;
                    setpoint_msg_.pose.position.x = current_setpoint_x_;
                    setpoint_msg_.pose.position.y = current_setpoint_y_;
                    setpoint_msg_.pose.position.z = current_setpoint_z_;
                    publishSetpoint();
                    ros::spinOnce();
                    rate.sleep();
                }

                // Move to next waypoint
                current_waypoint_index_++;

                if (current_waypoint_index_ < (int)waypoints_.size())
                {
                    // More waypoints remaining
                    target_wp_x_ = waypoints_[current_waypoint_index_].x;
                    target_wp_y_ = waypoints_[current_waypoint_index_].y;
                    mover_.setTarget(target_wp_x_, target_wp_y_, TARGET_ALTITUDE_);
                    waypoint_stable_since = ros::Time(0);
                    ROS_INFO("-> Flying to waypoint %d/%zu: (%.2f, %.2f)",
                             current_waypoint_index_ + 1,
                             waypoints_.size(),
                             target_wp_x_, target_wp_y_);
                }
                else
                {
                    // All waypoints completed. Return to origin at 45 degrees.
                    returning_diagonal = true;
                    paused_for_altitude = false;
                    mover_.setSpeed(0.20);
                    mover_.setTarget(0.0, 0.0, DIAGONAL_END_Z);
                    ROS_INFO("All waypoints completed. Returning to origin at "
                             "45 degrees: target=(0.00, 0.00, %.2f)",
                             DIAGONAL_END_Z);
                }
            }
        }
        else if (mission_active_ && returning_diagonal)
        {
            const double return_dx = current_pose_.pose.position.x;
            const double return_dy = current_pose_.pose.position.y;
            const double return_xy_dist =
                std::sqrt(return_dx * return_dx + return_dy * return_dy);
            const double return_z_error =
                std::abs(current_pose_.pose.position.z - DIAGONAL_END_Z);

            if (return_xy_dist < LANDING_XY_RADIUS &&
                return_z_error < LANDING_Z_RADIUS)
            {
                returning_diagonal = false;
                landing_vertical = true;
                mover_.setSpeed(0.12);
                mover_.setTarget(0.0, 0.0, LANDING_Z);
                ROS_INFO("Reached origin at z=%.2f. Starting vertical OFFBOARD descent.",
                         DIAGONAL_END_Z);
            }
        }
        else if (mission_active_ && landing_vertical)
        {
            const double landing_xy_dist = std::sqrt(
                current_pose_.pose.position.x * current_pose_.pose.position.x +
                current_pose_.pose.position.y * current_pose_.pose.position.y);

            if (landing_xy_dist < LANDING_XY_RADIUS &&
                current_pose_.pose.position.z <= LANDING_Z_RADIUS)
            {
                landing_vertical = false;
                landing_complete = true;
                mission_active_ = false;
                mission_started_ = false;
                current_setpoint_x_ = 0.0;
                current_setpoint_y_ = 0.0;
                current_setpoint_z_ = LANDING_Z;
                mover_.reset(0.0, 0.0, LANDING_Z);
                ROS_INFO("Landing position reached near (0,0,0). "
                         "Holding OFFBOARD ground setpoint; disarm manually.");
            }
        }
        else if (!landing_complete &&
                 mission_started_ &&
                 mover_.isTargetReached())
        {
            // Climb to 1.2m completed, start waypoint mission
            if (!waypoints_.empty())
            {
                mission_active_ = true;
                target_wp_x_ = waypoints_[0].x;
                target_wp_y_ = waypoints_[0].y;
                mover_.setTarget(target_wp_x_, target_wp_y_, TARGET_ALTITUDE_);
                waypoint_stable_since = ros::Time(0);
                ROS_INFO("-> Starting waypoint mission, flying to waypoint 1/%zu: (%.2f, %.2f)",
                         waypoints_.size(), target_wp_x_, target_wp_y_);
            }
        }

        // ============================================================
        // Smooth mover update + publish setpoint
        // ============================================================
        // Recompute after mission-state transitions. In particular, when the
        // last waypoint switches to diagonal return, this must become false
        // immediately so waypoint limiting cannot overwrite the return target.
        const bool normal_waypoint_flight =
            mission_active_ && !returning_diagonal && !landing_vertical;
        const bool altitude_pause_required =
            normal_waypoint_flight &&
            (paused_for_altitude
                ? abs_z_err > ALT_RESUME_XY
                : abs_z_err > ALT_PAUSE_XY);

        if (altitude_pause_required)
        {
            // Altitude dropped: freeze XY at current setpoint, only recover Z.
            // This keeps height hold from fighting horizontal tracking.
            ROS_WARN_THROTTLE(1.0,
                "Altitude error %.2f m (real_z=%.2f), pausing XY until within %.2f m",
                z_err, real_z, ALT_RESUME_XY);
            current_setpoint_z_ = TARGET_ALTITUDE_;
            mover_.setTarget(current_setpoint_x_, current_setpoint_y_, TARGET_ALTITUDE_);
            paused_for_altitude = true;
        }
        else
        {
            // After an altitude pause, re-arm the current waypoint target once.
            if (normal_waypoint_flight && paused_for_altitude)
            {
                mover_.setTarget(target_wp_x_, target_wp_y_, TARGET_ALTITUDE_);
                paused_for_altitude = false;
                ROS_INFO("Altitude recovered (real_z=%.2f), resuming XY toward waypoint",
                         real_z);
            }

            const double previous_setpoint_x = current_setpoint_x_;
            const double previous_setpoint_y = current_setpoint_y_;
            mover_.update(current_setpoint_x_, current_setpoint_y_, current_setpoint_z_);

            if (normal_waypoint_flight)
            {
                const double real_dx =
                    current_pose_.pose.position.x - target_wp_x_;
                const double real_dy =
                    current_pose_.pose.position.y - target_wp_y_;
                const double real_dist = std::sqrt(real_dx*real_dx + real_dy*real_dy);

                // Tighter approach: at 0.5 m -> 0.20 m/s; at 0.20 m -> 0.11 m/s.
                const double speed_limit = std::max(
                    WAYPOINT_MIN_SPEED,
                    std::min(WAYPOINT_MAX_SPEED,
                             WAYPOINT_SLOWDOWN_GAIN * real_dist));
                const double max_xy_step = speed_limit / SETPOINT_RATE_;

                const double step_x = current_setpoint_x_ - previous_setpoint_x;
                const double step_y = current_setpoint_y_ - previous_setpoint_y;
                const double xy_step = std::sqrt(step_x*step_x + step_y*step_y);
                if (xy_step > max_xy_step && xy_step > 1e-6)
                {
                    const double scale = max_xy_step / xy_step;
                    current_setpoint_x_ = previous_setpoint_x + step_x * scale;
                    current_setpoint_y_ = previous_setpoint_y + step_y * scale;

                    // SmoothMover may have marked the target as reached before
                    // this slower step was applied. Re-arm it so the setpoint
                    // continues all the way to the waypoint on later iterations.
                    mover_.setTarget(target_wp_x_, target_wp_y_, TARGET_ALTITUDE_);
                }
            }
        }

        // Pin commanded altitude only during normal waypoint flight / after climb.
        // Do not snap Z during diagonal return or vertical landing.
        if (normal_waypoint_flight ||
            (!returning_diagonal && !landing_vertical && !landing_complete &&
             mission_started_ && mover_.isTargetReached()))
        {
            current_setpoint_z_ = TARGET_ALTITUDE_;
        }

        if (landing_complete)
        {
            current_setpoint_x_ = 0.0;
            current_setpoint_y_ = 0.0;
            current_setpoint_z_ = LANDING_Z;
        }

        setpoint_msg_.pose.position.x = current_setpoint_x_;
        setpoint_msg_.pose.position.y = current_setpoint_y_;
        setpoint_msg_.pose.position.z = current_setpoint_z_;
        publishSetpoint();

        // Check if we lost OFFBOARD mode

        if (current_state_.mode != "OFFBOARD")
        {
            ROS_WARN_THROTTLE(5.0,
                "OFFBOARD mode lost! Current mode: %s. "
                "Pilot has manual control. Still sending setpoints...",
                current_state_.mode.c_str());
        }

        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("Offboard node finished.");
}

// ============================================================
// Main execution
// ============================================================
void OffboardNode::run()
{
    waitForConnection();
    waitForLocalPose();
    sendInitSetpoints();

    // Keep the whole pre-flight loop at the setpoint rate so the stream
    // NEVER drops below PX4's 2Hz / 0.5s offboard-loss threshold.
    ros::Rate rate(SETPOINT_RATE_);

    // ============================================================
    // Wait for START command from ground station.
    // IMPORTANT: keep publishing setpoints here, otherwise the stream
    // breaks while we wait and PX4 refuses to enter OFFBOARD later.
    // ============================================================
    ROS_INFO("Waiting for START command... (send waypoints first, then 'START')");
    while (ros::ok() && !mission_started_)
    {
        publishSetpoint();  // hold at current pose, keep stream alive
        ROS_INFO_THROTTLE(2.0,
            "[WAIT-START] connected=%d armed=%d mode=%s waypoints=%zu "
            "hold_sp=(%.2f, %.2f, %.2f)",
            current_state_.connected, current_state_.armed,
            current_state_.mode.c_str(), waypoints_.size(),
            setpoint_msg_.pose.position.x,
            setpoint_msg_.pose.position.y,
            setpoint_msg_.pose.position.z);
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("[WAIT-START] START received. Beginning arm + OFFBOARD sequence.");

    // ============================================================
    // Arm + switch to OFFBOARD, retrying once per second while the
    // setpoint stream keeps flowing. Success is judged from the FCU
    // state (armed && mode==OFFBOARD), NOT from the service ack, and
    // we never give up / exit early here.
    // ============================================================
    ros::Time last_request = ros::Time::now();
    while (ros::ok() &&
           !(current_state_.armed && current_state_.mode == "OFFBOARD"))
    {
        publishSetpoint();  // stream must stay alive across the switch

        if (current_state_.mode != "OFFBOARD" &&
            (ros::Time::now() - last_request > ros::Duration(1.0)))
        {
            ROS_INFO("[ARM-OFFB] Requesting OFFBOARD... (mode=%s armed=%d)",
                     current_state_.mode.c_str(), current_state_.armed);
            setOffboardMode();  // retry; logs its own success/failure
            last_request = ros::Time::now();
        }
        else if (!current_state_.armed &&
                 (ros::Time::now() - last_request > ros::Duration(1.0)))
        {
            ROS_INFO("[ARM-OFFB] Requesting ARM... (mode=%s armed=%d)",
                     current_state_.mode.c_str(), current_state_.armed);
            arm();  // retry; logs its own success/failure
            last_request = ros::Time::now();
        }

        ROS_INFO_THROTTLE(1.0,
            "[ARM-OFFB] waiting: armed=%d mode=%s",
            current_state_.armed, current_state_.mode.c_str());

        ros::spinOnce();
        rate.sleep();
    }

    if (!ros::ok())
        return;

    ROS_INFO("[ARM-OFFB] SUCCESS: armed=%d mode=%s. Entering hover loop.",
             current_state_.armed, current_state_.mode.c_str());

    hoverLoop();
}

