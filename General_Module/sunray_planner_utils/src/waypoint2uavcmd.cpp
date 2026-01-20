#include <ros/ros.h>

#include <geometry_msgs/PointStamped.h>
#include <sunray_msgs/UAVControlCMD.h>

#include <cmath>
#include <string>

namespace {
constexpr double kDegToRad = 0.0174532925199432957692;
}

class WaypointToUavCmd {
public:
  WaypointToUavCmd() : nh_("~") {
    nh_.param<std::string>("input_topic", input_topic_, std::string("/way_point"));
    nh_.param<std::string>("output_topic", output_topic_, std::string("/uav1/sunray/uav_control_cmd"));

    nh_.param<double>("publish_rate", publish_rate_, 5.0);
    nh_.param<double>("fixed_yaw_deg", fixed_yaw_deg_, 0.0);

    nh_.param<bool>("use_fixed_z", use_fixed_z_, false);
    nh_.param<double>("fixed_z", fixed_z_, 1.2);

    waypoint_sub_ = nh_.subscribe(input_topic_, 5, &WaypointToUavCmd::WaypointCallback, this);
    cmd_pub_ = nh_.advertise<sunray_msgs::UAVControlCMD>(output_topic_, 2);

    if (publish_rate_ > 0.0) {
      timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_), &WaypointToUavCmd::OnTimer, this);
    }

    ROS_INFO_STREAM("waypoint2uavcmd: routing " << input_topic_ << " -> " << output_topic_
                                                << " (cmd=CTRL_XyzPos)");
  }

private:
  void WaypointCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
    last_point_ = msg->point;
    has_last_point_ = true;
    PublishCommand();
  }

  void OnTimer(const ros::TimerEvent&) {
    if (!has_last_point_) {
      return;
    }
    PublishCommand();
  }

  void PublishCommand() {
    sunray_msgs::UAVControlCMD cmd;
    cmd.header.stamp = ros::Time::now();
    cmd.cmd = sunray_msgs::UAVControlCMD::CTRL_XyzPos;

    cmd.desired_pos[0] = static_cast<float>(last_point_.x);
    cmd.desired_pos[1] = static_cast<float>(last_point_.y);
    cmd.desired_pos[2] = static_cast<float>(use_fixed_z_ ? fixed_z_ : last_point_.z);

    cmd.desired_vel[0] = 0.0f;
    cmd.desired_vel[1] = 0.0f;
    cmd.desired_vel[2] = 0.0f;

    cmd.desired_acc[0] = 0.0f;
    cmd.desired_acc[1] = 0.0f;
    cmd.desired_acc[2] = 0.0f;

    cmd.desired_yaw = static_cast<float>(fixed_yaw_deg_ * kDegToRad);
    cmd.desired_yaw_rate = 0.0f;

    cmd_pub_.publish(cmd);
  }

  ros::NodeHandle nh_;
  ros::Subscriber waypoint_sub_;
  ros::Publisher cmd_pub_;
  ros::Timer timer_;

  std::string input_topic_;
  std::string output_topic_;

  double publish_rate_;
  double fixed_yaw_deg_;

  bool use_fixed_z_;
  double fixed_z_;

  bool has_last_point_{false};
  geometry_msgs::Point last_point_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint2uavcmd");
  WaypointToUavCmd node;
  ros::spin();
  return 0;
}
