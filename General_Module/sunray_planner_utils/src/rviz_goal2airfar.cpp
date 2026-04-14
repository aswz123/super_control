#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>

class RvizGoal2Airfar {
public:
  explicit RvizGoal2Airfar(ros::NodeHandle& nh) : nh_(nh) {
    nh_.param<std::string>("input_topic", input_topic_, std::string("/move_base_simple/goal"));
    nh_.param<std::string>("output_topic", output_topic_, std::string("/airfar/goal"));

    nh_.param<std::string>("target_frame", target_frame_, std::string("world"));
    nh_.param<bool>("override_frame", override_frame_, true);

    nh_.param<bool>("use_input_stamp", use_input_stamp_, false);

    nh_.param<bool>("use_fixed_z", use_fixed_z_, true);
    nh_.param<double>("fixed_z", fixed_z_, 1.0);

    nh_.param<bool>("use_current_z", use_current_z_, false);
    nh_.param<std::string>("odom_topic", odom_topic_, std::string("/uav1/sunray/gazebo_pose"));
    nh_.param<double>("z_offset", z_offset_, 0.0);

    pub_ = nh_.advertise<geometry_msgs::PointStamped>(output_topic_, 1, true);

    goal_sub_ = nh_.subscribe(input_topic_, 10, &RvizGoal2Airfar::goalCb, this);
    if (use_current_z_) {
      odom_sub_ = nh_.subscribe(odom_topic_, 50, &RvizGoal2Airfar::odomCb, this);
    }

    ROS_INFO_STREAM("rviz_goal2airfar: input=" << input_topic_ << " output=" << output_topic_);
    ROS_INFO_STREAM("rviz_goal2airfar: override_frame=" << (override_frame_ ? "true" : "false")
                                                  << " target_frame=" << target_frame_);
    ROS_INFO_STREAM("rviz_goal2airfar: use_fixed_z=" << (use_fixed_z_ ? "true" : "false")
                                                 << " fixed_z=" << fixed_z_);
    ROS_INFO_STREAM("rviz_goal2airfar: use_current_z=" << (use_current_z_ ? "true" : "false")
                                                   << " odom_topic=" << odom_topic_
                                                   << " z_offset=" << z_offset_);
  }

private:
  void odomCb(const nav_msgs::OdometryConstPtr& msg) {
    last_z_ = msg->pose.pose.position.z;
    have_odom_ = true;
  }

  void goalCb(const geometry_msgs::PoseStampedConstPtr& msg) {
    geometry_msgs::PointStamped out;

    out.header.stamp = use_input_stamp_ ? msg->header.stamp : ros::Time::now();
    out.header.frame_id = override_frame_ ? target_frame_ : msg->header.frame_id;

    out.point.x = msg->pose.position.x;
    out.point.y = msg->pose.position.y;

    if (use_fixed_z_) {
      out.point.z = fixed_z_;
    } else if (use_current_z_) {
      if (!have_odom_) {
        ROS_WARN_THROTTLE(2.0, "rviz_goal2airfar: waiting for odom (%s); falling back to fixed_z=%.2f", odom_topic_.c_str(), fixed_z_);
        out.point.z = fixed_z_;
      } else {
        out.point.z = last_z_ + z_offset_;
      }
    } else {
      out.point.z = msg->pose.position.z;
    }

    pub_.publish(out);
  }

  ros::NodeHandle nh_;
  ros::Publisher pub_;
  ros::Subscriber goal_sub_;
  ros::Subscriber odom_sub_;

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  bool override_frame_{true};
  bool use_input_stamp_{false};

  bool use_fixed_z_{true};
  double fixed_z_{1.0};

  bool use_current_z_{false};
  std::string odom_topic_;
  double z_offset_{0.0};

  bool have_odom_{false};
  double last_z_{0.0};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "rviz_goal2airfar");
  ros::NodeHandle nh("~");
  RvizGoal2Airfar node(nh);
  ros::spin();
  return 0;
}
