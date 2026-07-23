#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <cmath>
#include <vector>
#include <string>

mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;
std::vector<geometry_msgs::PoseStamped> waypoints;
ros::Time last_pose_time;
ros::Time last_req;

bool path_ready = false;
bool takeoff_done = false;
bool mission_done = false;
bool land_requested = false;
bool fail_safe_triggered = false;
bool wp_arrived = false;
bool setpoint_prestream_done = false;  // 100个setpoint是否发完
size_t wp_index = 0;
int setpoint_pre_count = 0;            // 已预发送数量
ros::Time wp_arrive_time;

double takeoff_alt = 1.2;
double arrive_thr = 0.15;
double takeoff_thr = 0.15;
double pose_timeout = 0.5;
double hover_time = 3.0;
double max_jump = 2.0;
int pre_setpoint_num = 100;            // 切OFFBOARD前必须发满的数量
int min_wp_count = 1;
int max_wp_count = 200;
std::string path_topic = "/planned_path";

void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
  current_state = *msg;
}

void pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
  current_pose = *msg;
  last_pose_time = ros::Time::now();
}

bool is_pose_valid()
{
  if (last_pose_time.isZero())
    return false;
  return (ros::Time::now() - last_pose_time).toSec() < pose_timeout;
}

double dist_xy(double x1, double y1, double x2, double y2)
{
  return std::hypot(x1 - x2, y1 - y2);
}

bool validate_path(const std::vector<geometry_msgs::PoseStamped>& path, std::string& err)
{
  if ((int)path.size() < min_wp_count)
  {
    err = "航点数量过少";
    return false;
  }
  if ((int)path.size() > max_wp_count)
  {
    err = "航点数量过多";
    return false;
  }

  for (size_t i = 0; i < path.size(); ++i)
  {
    const auto& p = path[i].pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      err = "存在非法坐标(NaN/Inf)";
      return false;
    }
    if (p.x < -5.0 || p.x > 1.0 || p.y < -1.0 || p.y > 4.0)
    {
      err = "航点超出场地范围";
      return false;
    }
    if (i > 0)
    {
      const auto& prev = path[i - 1].pose.position;
      if (dist_xy(prev.x, prev.y, p.x, p.y) > max_jump)
      {
        err = "相邻航点跨度过大";
        return false;
      }
    }
  }
  return true;
}

void path_cb(const nav_msgs::Path::ConstPtr& msg)
{
  if (msg->poses.empty())
  {
    ROS_WARN("收到空路径, 忽略");
    return;
  }

  bool is_flying = current_state.armed &&
                   current_state.mode == "OFFBOARD" &&
                   !mission_done;
  if (is_flying)
  {
    ROS_WARN("正在飞行, 忽略新路径");
    return;
  }

  std::string err;
  if (!validate_path(msg->poses, err))
  {
    ROS_ERROR("路径非法: %s, 拒绝执行", err.c_str());
    return;
  }

  waypoints = msg->poses;
  path_ready = true;
  takeoff_done = false;
  mission_done = false;
  land_requested = false;
  fail_safe_triggered = false;
  wp_arrived = false;
  setpoint_prestream_done = false;
  setpoint_pre_count = 0;
  wp_index = 0;

  ROS_INFO("收到合法Path, 共%zu点. 流程: 连发%d个setpoint -> OFFBOARD -> 解锁",
           waypoints.size(), pre_setpoint_num);
}

bool request_land(ros::ServiceClient& mode_client, const std::string& reason)
{
  if (land_requested)
    return true;

  ROS_WARN("请求降落[%s] -> AUTO.LAND", reason.c_str());
  mavros_msgs::SetMode land_mode;
  land_mode.request.custom_mode = "AUTO.LAND";
  if (mode_client.call(land_mode) && land_mode.response.mode_sent)
  {
    land_requested = true;
    mission_done = true;
    ROS_INFO("AUTO.LAND 已切换");
    return true;
  }
  ROS_ERROR("AUTO.LAND 切换失败");
  return false;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mission_controller");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  pnh.param("takeoff_alt", takeoff_alt, takeoff_alt);
  pnh.param("arrive_thr", arrive_thr, arrive_thr);
  pnh.param("takeoff_thr", takeoff_thr, takeoff_thr);
  pnh.param("pose_timeout", pose_timeout, pose_timeout);
  pnh.param("hover_time", hover_time, hover_time);
  pnh.param("max_jump", max_jump, max_jump);
  pnh.param("pre_setpoint_num", pre_setpoint_num, pre_setpoint_num);
  pnh.param<std::string>("path_topic", path_topic, path_topic);

  last_pose_time = ros::Time(0);
  last_req = ros::Time::now();

  ros::Subscriber state_sub =
      nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber pose_sub =
      nh.subscribe<geometry_msgs::PoseStamped>("mavros/local_position/pose", 10, pose_cb);
  ros::Subscriber path_sub =
      nh.subscribe<nav_msgs::Path>(path_topic, 1, path_cb);

  ros::Publisher sp_pub =
      nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);

  ros::ServiceClient arm_client =
      nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient mode_client =
      nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  ros::Rate rate(20.0);  // 20Hz: 100个约需5秒

  ROS_INFO("等待飞控连接...");
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }
  ROS_INFO("飞控已连接, 等待Path: %s", path_topic.c_str());

  geometry_msgs::PoseStamped sp;
  sp.header.frame_id = "map";
  sp.pose.orientation.w = 1.0;

  while (ros::ok())
  {
    ros::spinOnce();

    const bool pose_ok = is_pose_valid();
    const bool armed_offboard =
        current_state.armed && (current_state.mode == "OFFBOARD");

    // ---- 已请求LAND：不再发z=0 ----
    if (land_requested)
    {
      if (current_state.mode != "AUTO.LAND" &&
          (ros::Time::now() - last_req > ros::Duration(2.0)))
      {
        request_land(mode_client, "retry");
        last_req = ros::Time::now();
      }
      if (!current_state.armed)
        ROS_INFO_THROTTLE(2.0, "已落地并上锁");
      else
        ROS_INFO_THROTTLE(2.0, "AUTO.LAND 降落中...");
      rate.sleep();
      continue;
    }

    // ---- 故障安全 ----
    if (takeoff_done && !mission_done && !fail_safe_triggered)
    {
      if (!pose_ok || !current_state.connected || !armed_offboard)
      {
        fail_safe_triggered = true;
        std::string reason = !pose_ok ? "pose_timeout" :
                             (!current_state.connected ? "fcu_disconnect" : "left_offboard");
        request_land(mode_client, reason);
        rate.sleep();
        continue;
      }
    }

    // ---- 1) 还没Path：原地刷setpoint（保持流）----
    if (!path_ready)
    {
      sp.header.stamp = ros::Time::now();
      if (pose_ok)
      {
        sp.pose.position = current_pose.pose.position;
        sp.pose.position.z = std::max(0.0, current_pose.pose.position.z);
      }
      else
      {
        sp.pose.position.x = 0.0;
        sp.pose.position.y = 0.0;
        sp.pose.position.z = 0.0;
      }
      sp_pub.publish(sp);
      rate.sleep();
      continue;
    }

    // ---- 2) 起飞阶段 ----
    // 目标点：wp0 的 XY + 定高
    sp.header.stamp = ros::Time::now();
    sp.pose.position.x = waypoints[0].pose.position.x;
    sp.pose.position.y = waypoints[0].pose.position.y;
    sp.pose.position.z = takeoff_alt;
    sp_pub.publish(sp);

    if (!takeoff_done)
    {
      // ===== 步骤A：先连续发送满100个setpoint，期间不切模式、不解锁 =====
      if (!setpoint_prestream_done)
      {
        setpoint_pre_count++;
        ROS_INFO_THROTTLE(0.5, "预发送Setpoint: %d / %d",
                          setpoint_pre_count, pre_setpoint_num);

        if (setpoint_pre_count >= pre_setpoint_num)
        {
          setpoint_prestream_done = true;
          ROS_INFO("已连续发送%d个Setpoint, 下一步: 请求OFFBOARD", pre_setpoint_num);
        }

        rate.sleep();
        continue;  // 重要：未满100个，绝不OFFBOARD/解锁
      }

      // 无定位不进入后续
      if (!pose_ok)
      {
        ROS_WARN_THROTTLE(1.0, "定位无效, 等待pose");
        rate.sleep();
        continue;
      }

      // ===== 步骤B：请求OFFBOARD =====
      if (current_state.mode != "OFFBOARD")
      {
        if (ros::Time::now() - last_req > ros::Duration(2.0))
        {
          mavros_msgs::SetMode offb;
          offb.request.custom_mode = "OFFBOARD";
          if (mode_client.call(offb) && offb.response.mode_sent)
            ROS_INFO("已请求 OFFBOARD");
          last_req = ros::Time::now();
        }
        rate.sleep();
        continue;  // 没进OFFBOARD前不解锁
      }

      // ===== 步骤C：OFFBOARD成功后再解锁 =====
      if (!current_state.armed)
      {
        if (ros::Time::now() - last_req > ros::Duration(2.0))
        {
          mavros_msgs::CommandBool arm;
          arm.request.value = true;
          if (arm_client.call(arm) && arm.response.success)
            ROS_INFO("已请求解锁");
          last_req = ros::Time::now();
        }
        rate.sleep();
        continue;
      }

      // ===== 起飞到位判定 =====
      if (armed_offboard &&
          std::fabs(current_pose.pose.position.z - takeoff_alt) < takeoff_thr &&
          dist_xy(current_pose.pose.position.x, current_pose.pose.position.y,
                  waypoints[0].pose.position.x, waypoints[0].pose.position.y) < arrive_thr)
      {
        takeoff_done = true;
        if (waypoints.size() >= 2)
        {
          wp_index = 1;  // 不重复飞wp0
          wp_arrived = false;
          ROS_INFO("起飞完成, 从航点1开始");
        }
        else
        {
          request_land(mode_client, "single_wp_done");
        }
      }

      rate.sleep();
      continue;
    }

    // ---- 3) 跟点 ----
    if (!mission_done && wp_index < waypoints.size())
    {
      sp.header.stamp = ros::Time::now();
      sp.pose.position.x = waypoints[wp_index].pose.position.x;
      sp.pose.position.y = waypoints[wp_index].pose.position.y;
      sp.pose.position.z = takeoff_alt;
      sp_pub.publish(sp);

      if (!pose_ok)
      {
        ROS_WARN_THROTTLE(1.0, "跟点中定位超时");
        rate.sleep();
        continue;
      }

      double dxy = dist_xy(current_pose.pose.position.x,
                           current_pose.pose.position.y,
                           sp.pose.position.x,
                           sp.pose.position.y);

      if (!wp_arrived)
      {
        if (dxy < arrive_thr)
        {
          wp_arrived = true;
          wp_arrive_time = ros::Time::now();
          ROS_INFO("到达航点 %zu/%zu, 停留 %.1fs",
                   wp_index + 1, waypoints.size(), hover_time);
        }
      }
      else
      {
        if (dxy > arrive_thr * 1.5)
        {
          wp_arrived = false;
          ROS_WARN("悬停漂移过大, 重新对准");
        }
        else if ((ros::Time::now() - wp_arrive_time).toSec() >= hover_time)
        {
          ROS_INFO("航点 %zu 停留完成", wp_index + 1);
          wp_index++;
          wp_arrived = false;
        }
        else
        {
          double stayed = (ros::Time::now() - wp_arrive_time).toSec();
          ROS_INFO_THROTTLE(1.0, "悬停中 %.1f/%.1f s", stayed, hover_time);
        }
      }
    }
    else if (!mission_done)
    {
      request_land(mode_client, "mission_complete");
    }

    rate.sleep();
  }

  return 0;
}
