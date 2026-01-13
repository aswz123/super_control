#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <algorithm>
#include <cmath>

namespace {
constexpr double kDegToRad = 0.0174532925199432957692;

inline double ClampDouble(double v, double lo, double hi) {
  return std::min(std::max(v, lo), hi);
}

inline double Dist2D(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}
}  // namespace

class WaypointBridge {
public:
  WaypointBridge() : nh_("~") {
    nh_.param<std::string>("input_topic", input_topic_, std::string("/way_point"));
    nh_.param<std::string>("output_topic", output_topic_, std::string("/goal_1"));
    nh_.param<std::string>("target_frame", target_frame_, std::string("world"));
    nh_.param<bool>("override_frame", override_frame_, true);
    nh_.param<bool>("use_input_stamp", use_input_stamp_, true);
    nh_.param<double>("fixed_yaw_deg", fixed_yaw_deg_, 0.0);

    nh_.param<double>("min_publish_interval", min_publish_interval_, 0.0);
    nh_.param<double>("min_publish_distance", min_publish_distance_, 0.0);
    nh_.param<bool>("use_3d_distance", use_3d_distance_, true);

    nh_.param<double>("max_jump_distance", max_jump_distance_, 0.0);

    nh_.param<int>("require_stable_count", require_stable_count_, 1);
    nh_.param<double>("stable_tolerance", stable_tolerance_, 0.0);

    nh_.param<bool>("use_fixed_z", use_fixed_z_, false);
    nh_.param<double>("fixed_z", fixed_z_, 1.2);
    nh_.param<bool>("use_clamp_z", use_clamp_z_, false);
    nh_.param<double>("clamp_z_min", clamp_z_min_, 0.0);
    nh_.param<double>("clamp_z_max", clamp_z_max_, 1e9);

    nh_.param<std::string>("final_goal_topic", final_goal_topic_, std::string("/goal"));
    nh_.param<bool>("enable_progress_filter", enable_progress_filter_, false);
    nh_.param<double>("max_goal_regress", max_goal_regress_, 0.0);

    waypoint_sub_ = nh_.subscribe(input_topic_, 5, &WaypointBridge::WaypointCallback, this);
    final_goal_sub_ = nh_.subscribe(final_goal_topic_, 2, &WaypointBridge::FinalGoalCallback, this);
    goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(output_topic_, 5);

    ROS_INFO_STREAM("waypoint2goal: routing " << input_topic_ << " -> " << output_topic_);
  }

private:
  void FinalGoalCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
    final_goal_point_ = msg->point;
    has_final_goal_ = true;
  }

  void WaypointCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
    const ros::Time now = ros::Time::now();

    double effective_z = msg->point.z;
    if (use_fixed_z_) {
      effective_z = fixed_z_;
    } else if (use_clamp_z_) {
      if (clamp_z_min_ > clamp_z_max_) {
        std::swap(clamp_z_min_, clamp_z_max_);
      }
      effective_z = ClampDouble(effective_z, clamp_z_min_, clamp_z_max_);
    }

    geometry_msgs::Point effective_point;
    effective_point.x = msg->point.x;
    effective_point.y = msg->point.y;
    effective_point.z = effective_z;

    if (require_stable_count_ < 1) {
      require_stable_count_ = 1;
    }
    if (stable_tolerance_ < 0.0) {
      stable_tolerance_ = 0.0;
    }
    if (max_jump_distance_ < 0.0) {
      max_jump_distance_ = 0.0;
    }
    if (max_goal_regress_ < 0.0) {
      max_goal_regress_ = 0.0;
    }

    // Anti-backtracking: reject candidates that move noticeably away from the final goal.
    if (enable_progress_filter_ && has_final_goal_ && has_last_pub_) {
      const double last_to_goal = Dist2D(last_pub_point_, final_goal_point_);
      const double cand_to_goal = Dist2D(effective_point, final_goal_point_);
      if (cand_to_goal > last_to_goal + max_goal_regress_) {
        last_recv_point_ = effective_point;
        stable_count_ = 1;
        has_last_recv_ = true;
        return;
      }
    }

    // Reject large XY jumps to prevent oscillation between far-away candidates.
    if (max_jump_distance_ > 0.0 && has_last_pub_) {
      const double jump_xy = Dist2D(effective_point, last_pub_point_);
      if (jump_xy > max_jump_distance_) {
        last_recv_point_ = effective_point;
        stable_count_ = 1;
        has_last_recv_ = true;
        return;
      }
    }

    // Stability gating (based on XY only).
    if (!has_last_recv_) {
      last_recv_point_ = effective_point;
      stable_count_ = 1;
      has_last_recv_ = true;
    } else {
      const double recv_dist_xy = Dist2D(effective_point, last_recv_point_);
      if (stable_tolerance_ > 0.0 && recv_dist_xy > stable_tolerance_) {
        last_recv_point_ = effective_point;
        stable_count_ = 1;
      } else {
        stable_count_++;
      }
    }
    if (require_stable_count_ > 1 && stable_count_ < require_stable_count_) {
      return;
    }

    // Debounce / rate limit against the last published goal.
    if (has_last_pub_) {
      const double dt = (now - last_pub_time_).toSec();
      const double dx = effective_point.x - last_pub_point_.x;
      const double dy = effective_point.y - last_pub_point_.y;
      const double dz = effective_point.z - last_pub_point_.z;
      const double dist_xy = std::sqrt(dx * dx + dy * dy);
      const double dist = use_3d_distance_ ? std::sqrt(dx * dx + dy * dy + dz * dz) : dist_xy;

      const bool too_soon = (min_publish_interval_ > 0.0) && (dt < min_publish_interval_);
      if (too_soon) {
        return;
      }

      const bool too_close = (min_publish_distance_ > 0.0) && (dist < min_publish_distance_);
      if (too_close) {
        return;
      }
    }

    geometry_msgs::PoseStamped goal;
    goal.header.stamp = use_input_stamp_ ? msg->header.stamp : ros::Time::now();
    goal.header.frame_id = override_frame_ ? target_frame_ : msg->header.frame_id;
    goal.pose.position.x = effective_point.x;
    goal.pose.position.y = effective_point.y;
    goal.pose.position.z = effective_point.z;

    const double yaw_rad = fixed_yaw_deg_ * kDegToRad;
    goal.pose.orientation.x = 0.0;
    goal.pose.orientation.y = 0.0;
    goal.pose.orientation.z = sin(yaw_rad / 2.0);
    goal.pose.orientation.w = cos(yaw_rad / 2.0);

    goal_pub_.publish(goal);

    last_pub_time_ = now;
    last_pub_point_ = effective_point;
    has_last_pub_ = true;
  }

  ros::NodeHandle nh_;
  ros::Subscriber waypoint_sub_;
  ros::Subscriber final_goal_sub_;
  ros::Publisher goal_pub_;

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  bool override_frame_;
  bool use_input_stamp_;

  double fixed_yaw_deg_;

  double min_publish_interval_;
  double min_publish_distance_;
  bool use_3d_distance_;

  double max_jump_distance_;

  int require_stable_count_;
  double stable_tolerance_;
  bool has_last_recv_{false};
  geometry_msgs::Point last_recv_point_;
  int stable_count_{0};

  bool use_fixed_z_;
  double fixed_z_;
  bool use_clamp_z_;
  double clamp_z_min_;
  double clamp_z_max_;

  std::string final_goal_topic_;
  bool enable_progress_filter_;
  double max_goal_regress_;
  bool has_final_goal_{false};
  geometry_msgs::Point final_goal_point_;

  bool has_last_pub_{false};
  ros::Time last_pub_time_;
  geometry_msgs::Point last_pub_point_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint2goal");
  WaypointBridge bridge;
  ros::spin();
  return 0;
}
