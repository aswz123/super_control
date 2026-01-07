#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <cmath>

namespace {
constexpr double kDegToRad = 0.0174532925199432957692;
}

class WaypointBridge {
public:
  WaypointBridge() : nh_("~") {
    nh_.param<std::string>("input_topic", input_topic_, std::string("/way_point"));
    nh_.param<std::string>("output_topic", output_topic_, std::string("/goal_1"));
    nh_.param<std::string>("target_frame", target_frame_, std::string("world"));
    nh_.param<bool>("override_frame", override_frame_, true);
    nh_.param<bool>("use_input_stamp", use_input_stamp_, true);
    nh_.param<double>("fixed_yaw_deg", fixed_yaw_deg_, 0.0);

    waypoint_sub_ = nh_.subscribe(input_topic_, 5, &WaypointBridge::WaypointCallback, this);
    goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(output_topic_, 5);

    ROS_INFO_STREAM("waypoint2goal: routing " << input_topic_ << " -> " << output_topic_);
  }

private:
  void WaypointCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
    geometry_msgs::PoseStamped goal;
    goal.header.stamp = use_input_stamp_ ? msg->header.stamp : ros::Time::now();
    goal.header.frame_id = override_frame_ ? target_frame_ : msg->header.frame_id;
    goal.pose.position.x = msg->point.x;
    goal.pose.position.y = msg->point.y;
    goal.pose.position.z = msg->point.z;

    const double yaw_rad = fixed_yaw_deg_ * kDegToRad;
    goal.pose.orientation.x = 0.0;
    goal.pose.orientation.y = 0.0;
    goal.pose.orientation.z = sin(yaw_rad / 2.0);
    goal.pose.orientation.w = cos(yaw_rad / 2.0);

    goal_pub_.publish(goal);
  }

  ros::NodeHandle nh_;
  ros::Subscriber waypoint_sub_;
  ros::Publisher goal_pub_;
  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  bool override_frame_;
  bool use_input_stamp_;
  double fixed_yaw_deg_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint2goal");
  WaypointBridge bridge;
  ros::spin();
  return 0;
}
