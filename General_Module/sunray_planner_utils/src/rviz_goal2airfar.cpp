#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>

class RvizGoal2Airfar {
public:
  RvizGoal2Airfar() : nh_("~") {
    nh_.param<std::string>("input_topic", input_topic_, std::string("/move_base_simple/goal"));
    nh_.param<std::string>("output_topic", output_topic_, std::string("/goal"));
    nh_.param<std::string>("target_frame", target_frame_, std::string("world"));
    nh_.param<bool>("override_frame", override_frame_, true);
    nh_.param<bool>("use_input_stamp", use_input_stamp_, true);
    nh_.param<bool>("use_fixed_z", use_fixed_z_, false);
    nh_.param<double>("fixed_z", fixed_z_, 1.2);

    sub_ = nh_.subscribe(input_topic_, 5, &RvizGoal2Airfar::cb, this);
    pub_ = nh_.advertise<geometry_msgs::PointStamped>(output_topic_, 5);

    ROS_INFO_STREAM("rviz_goal2airfar: routing " << input_topic_ << " -> " << output_topic_);
  }

private:
  void cb(const geometry_msgs::PoseStamped::ConstPtr &msg) {
    geometry_msgs::PointStamped out;
    out.header = msg->header;
    out.header.stamp = use_input_stamp_ ? msg->header.stamp : ros::Time::now();
    if (override_frame_) {
      out.header.frame_id = target_frame_;
    }
    out.point = msg->pose.position;
    if (use_fixed_z_) {
      out.point.z = fixed_z_;
    }
    pub_.publish(out);
  }

  ros::NodeHandle nh_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  bool override_frame_;
  bool use_input_stamp_;
  bool use_fixed_z_;
  double fixed_z_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "rviz_goal2airfar");
  RvizGoal2Airfar node;
  ros::spin();
  return 0;
}
