/**
 * target_publisher.cpp - WASD keyboard + direct coordinate input
 *
 * Two input modes:
 *   1. WASD keys: move one grid at a time
 *   2. Type "x y": fly directly to grid(x,y)
 *
 * Grid range:
 *   X (nose direction): 0 ~ 6  (7 grids, real 0 ~ 3.0m)
 *   Y (left direction): 0 ~ 8  (9 grids, real 0 ~ 4.0m)
 *
 * Usage:
 *   rosrun offboard_node target_publisher_node
 */

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <string>
#include <sstream>
#include <iostream>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/select.h>

// Grid configuration
const int GRID_X_MAX = 6;   // 7 grids in X (nose) direction
const int GRID_Y_MAX = 8;   // 9 grids in Y (left) direction
const double GRID_SIZE = 0.5;   // meters per grid
const double HOVER_Z = 1.2;     // fixed hover altitude

// Current grid position
int current_gx = 0;
int current_gy = 0;

// Current real pose (from /mavros/local_position/pose)
double real_x = 0.0;
double real_y = 0.0;
double real_z = 0.0;
geometry_msgs::Quaternion real_orientation;
bool pose_received = false;

// ROS publisher
ros::Publisher* pub_ptr = nullptr;

// ============================================================
// Pose callback: update current real position
// ============================================================
void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    real_x = msg->pose.position.x;
    real_y = msg->pose.position.y;
    real_z = msg->pose.position.z;
    real_orientation = msg->pose.orientation;
    pose_received = true;
}

// ============================================================
// Validate grid coordinates
// ============================================================
bool isValidGrid(int gx, int gy)
{
    if (gx < 0 || gx > GRID_X_MAX)
    {
        ROS_WARN("x out of range! x [0-%d]", GRID_X_MAX);
        return false;
    }
    if (gy < 0 || gy > GRID_Y_MAX)
    {
        ROS_WARN("y out of range! y [0-%d]", GRID_Y_MAX);
        return false;
    }
    return true;
}

// ============================================================
// Publish target to /target_position
// ============================================================
void publishTarget(int gx, int gy, double z)
{
    double target_x = gx * GRID_SIZE;
    double target_y = gy * GRID_SIZE;

    geometry_msgs::PoseStamped msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "map";
    msg.pose.position.x = target_x;
    msg.pose.position.y = target_y;
    msg.pose.position.z = z;
    msg.pose.orientation = real_orientation;

    pub_ptr->publish(msg);

    if (z == 0.0)
        ROS_INFO("-> Landing: z=0.00");
    else
        ROS_INFO("-> Moving: grid(%d,%d) = real(%.2f, %.2f, %.1f)",
                 gx, gy, target_x, target_y, z);
}

// ============================================================
// Display current status
// ============================================================
void displayStatus()
{
    int near_gx = static_cast<int>(std::round(real_x / GRID_SIZE));
    int near_gy = static_cast<int>(std::round(real_y / GRID_SIZE));

    if (near_gx < 0) near_gx = 0;
    if (near_gx > GRID_X_MAX) near_gx = GRID_X_MAX;
    if (near_gy < 0) near_gy = 0;
    if (near_gy > GRID_Y_MAX) near_gy = GRID_Y_MAX;

    ROS_INFO("Current: real(%.2f, %.2f, %.2f) ≈ grid(%d,%d)",
             real_x, real_y, real_z, near_gx, near_gy);
}

// ============================================================
// Process a single line of input
// ============================================================
void processLine(const std::string& line)
{
    if (line.empty())
        return;

    // Single character commands
    if (line.length() == 1)
    {
        char ch = line[0];
        switch (ch)
        {
            case 'w':
            case 'W':
                if (current_gx < GRID_X_MAX)
                {
                    current_gx++;
                    publishTarget(current_gx, current_gy, HOVER_Z);
                }
                else
                    ROS_WARN("X already at max (%d)!", GRID_X_MAX);
                return;

            case 's':
            case 'S':
                if (current_gx > 0)
                {
                    current_gx--;
                    publishTarget(current_gx, current_gy, HOVER_Z);
                }
                else
                    ROS_WARN("X already at min (0)!");
                return;

            case 'a':
            case 'A':
                if (current_gy < GRID_Y_MAX)
                {
                    current_gy++;
                    publishTarget(current_gx, current_gy, HOVER_Z);
                }
                else
                    ROS_WARN("Y already at max (%d)!", GRID_Y_MAX);
                return;

            case 'd':
            case 'D':
                if (current_gy > 0)
                {
                    current_gy--;
                    publishTarget(current_gx, current_gy, HOVER_Z);
                }
                else
                    ROS_WARN("Y already at min (0)!");
                return;

            case 'q':
            case 'Q':
                ROS_INFO("Landing...");
                publishTarget(current_gx, current_gy, 0.0);
                return;

            case 'p':
            case 'P':
                displayStatus();
                return;

            default:
                return;
        }
    }

    // Try to parse as "x y" coordinates
    std::stringstream ss(line);
    int gx, gy;
    if (ss >> gx >> gy)
    {
        if (isValidGrid(gx, gy))
        {
            current_gx = gx;
            current_gy = gy;
            publishTarget(current_gx, current_gy, HOVER_Z);
        }
    }
    else
    {
        ROS_WARN("Invalid input! Use: x y  (e.g. '4 2') or WASD keys");
    }
}

// ============================================================
// Main
// ============================================================
int main(int argc, char** argv)
{
    ros::init(argc, argv, "target_publisher");
    ros::NodeHandle nh;

    ros::Publisher target_pub = nh.advertise<geometry_msgs::PoseStamped>(
        "/target_position", 10);
    pub_ptr = &target_pub;

    ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        "/mavros/local_position/pose", 10, poseCb);

    // Wait for pose
    ROS_INFO("Waiting for position estimate...");
    ros::Rate wait_rate(10);
    while (ros::ok() && !pose_received)
    {
        ros::spinOnce();
        wait_rate.sleep();
    }

    // Initialize grid from current position
    current_gx = static_cast<int>(std::round(real_x / GRID_SIZE));
    current_gy = static_cast<int>(std::round(real_y / GRID_SIZE));
    if (current_gx < 0) current_gx = 0;
    if (current_gx > GRID_X_MAX) current_gx = GRID_X_MAX;
    if (current_gy < 0) current_gy = 0;
    if (current_gy > GRID_Y_MAX) current_gy = GRID_Y_MAX;

    ROS_INFO("========================================");
    ROS_INFO("  WASD Grid Control - 9x7 Grid");
    ROS_INFO("========================================");
    ROS_INFO("  W: X+1 (forward)   S: X-1 (back)");
    ROS_INFO("  A: Y+1 (left)      D: Y-1 (right)");
    ROS_INFO("  Or type: x y  (e.g. '4 2')");
    ROS_INFO("  Q: Land  P: Status");
    ROS_INFO("  X range: 0~%d  Y range: 0~%d", GRID_X_MAX, GRID_Y_MAX);
    ROS_INFO("========================================");

    displayStatus();

    // Set stdin to line-buffered mode for getline
    // We'll use a simple approach: read full lines with std::getline
    // This means WASD keys need Enter too, but it's simpler and more robust

    // Switch to canonical mode for line input
    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag |= ICANON | ECHO;  // Line buffered with echo
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);

    std::string line;
    while (ros::ok())
    {
        std::cout << "> ";
        std::cout.flush();

        if (!std::getline(std::cin, line))
            break;

        // Trim whitespace
        line.erase(0, line.find_first_not_of(" \t\n\r"));
        line.erase(line.find_last_not_of(" \t\n\r") + 1);

        processLine(line);
        ros::spinOnce();
    }

    // Restore terminal
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);

    ROS_INFO("Bye!");
    return 0;
}
