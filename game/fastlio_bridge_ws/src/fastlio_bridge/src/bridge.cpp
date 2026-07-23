#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <Eigen/Eigen>
#include <cmath>
#include <queue>

Eigen::Vector3d p_lidar_body(0, 0, 0);
Eigen::Quaterniond q_mav = Eigen::Quaterniond::Identity();
Eigen::Quaterniond q_px4_odom = Eigen::Quaterniond::Identity();

// 把角度差归一化到 (-pi, pi]
double normalizeAngle(double a)
{
    while (a > M_PI)  a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

class SlidingWindowAverage {
public:
    SlidingWindowAverage(int windowSize)
        : windowSize(windowSize), windowSum(0.0), windowAvg(0.0) {}

    double addData(double newData)
    {
        // 用归一化后的差值判断，避免 ±pi 附近误判为跳变
        if (!dataQueue.empty() &&
            fabs(normalizeAngle(newData - dataQueue.back())) > 0.05)
        {
            dataQueue = std::queue<double>();
            windowSum = 0.0;
            dataQueue.push(newData);
            windowSum += newData;
        }
        else
        {
            dataQueue.push(newData);
            windowSum += newData;
        }

        if ((int)dataQueue.size() > windowSize)
        {
            windowSum -= dataQueue.front();
            dataQueue.pop();
        }

        windowAvg = windowSum / dataQueue.size();
        return windowAvg;
    }

    int get_size() const { return (int)dataQueue.size(); }
    double get_avg() const { return windowAvg; }

private:
    int windowSize;
    double windowSum;
    double windowAvg;
    std::queue<double> dataQueue;
};

const int windowSize = 20;  // 稍微加大，等 PX4 yaw 更稳再锁定
SlidingWindowAverage swa(windowSize);

double fromQuaternion2yaw(const Eigen::Quaterniond &q)
{
    return atan2(2.0 * (q.x() * q.y() + q.w() * q.z()),
                 q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
}

void vins_callback(const nav_msgs::Odometry::ConstPtr &msg)
{
    p_lidar_body = Eigen::Vector3d(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z);

    q_mav = Eigen::Quaterniond(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z);
    q_mav.normalize();
}

void px4_odom_callback(const nav_msgs::Odometry::ConstPtr &msg)
{
    q_px4_odom = Eigen::Quaterniond(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z);
    q_px4_odom.normalize();
    swa.addData(fromQuaternion2yaw(q_px4_odom));
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "vins_to_mavros");
    ros::NodeHandle nh("~");

    ros::Subscriber slam_sub =
        nh.subscribe<nav_msgs::Odometry>("/Odometry", 100, vins_callback);
    ros::Subscriber px4_odom_sub =
        nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 5, px4_odom_callback);

    ros::Publisher vision_pub =
        nh.advertise<geometry_msgs::PoseStamped>("/mavros/vision_pose/pose", 10);

    ros::Rate rate(20.0);

    float init_yaw = 0.0f;
    bool init_flag = false;
    Eigen::Quaterniond init_q = Eigen::Quaterniond::Identity();

    ROS_INFO("Waiting for PX4 yaw to stabilize (%d samples)...", windowSize);

    while (ros::ok())
    {
        // 锁定初始航向：用 PX4 稳定后的 yaw 把雷达系对齐到 ENU
        if (swa.get_size() == windowSize && !init_flag)
        {
            init_yaw = static_cast<float>(swa.get_avg());
            init_flag = true;
            init_q = Eigen::AngleAxisd(init_yaw, Eigen::Vector3d::UnitZ())
                   * Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY())
                   * Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitX());

            ROS_WARN("Bridge init_yaw locked = %.3f rad (%.1f deg). Start publishing vision pose.",
                     init_yaw, init_yaw * 180.0 / M_PI);
        }

        if (init_flag)
        {
            geometry_msgs::PoseStamped vision;

            // 位置：旋转到 ENU
            Eigen::Vector3d p_enu = init_q * p_lidar_body;
            vision.pose.position.x = p_enu.x();
            vision.pose.position.y = p_enu.y();
            vision.pose.position.z = p_enu.z();

            // 姿态：同样乘上 init_q，避免 vision yaw 一直≈0 和 PX4 冲突
            Eigen::Quaterniond q_enu = init_q * q_mav;
            q_enu.normalize();
            vision.pose.orientation.x = q_enu.x();
            vision.pose.orientation.y = q_enu.y();
            vision.pose.orientation.z = q_enu.z();
            vision.pose.orientation.w = q_enu.w();

            vision.header.stamp = ros::Time::now();
            vision.header.frame_id = "map";
            vision_pub.publish(vision);

            ROS_INFO_THROTTLE(1.0,
                "ENU pos[%.3f, %.3f, %.3f]  q[%.3f, %.3f, %.3f, %.3f]  yaw=%.1f deg",
                p_enu.x(), p_enu.y(), p_enu.z(),
                q_enu.x(), q_enu.y(), q_enu.z(), q_enu.w(),
                fromQuaternion2yaw(q_enu) * 180.0 / M_PI);
        }

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
