#include <algorithm>
#include <string>

#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <sunray_msgs/PositionCommand.h>

class QuadPosCmdBridge
{
public:
    QuadPosCmdBridge()
    {
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~");

        pnh.param<std::string>("input_topic", input_topic_, std::string("/uav1/pos_cmd"));
        pnh.param<std::string>("output_topic", output_topic_, std::string("/uav1/pos_cmd_sunray"));

        pub_ = nh.advertise<sunray_msgs::PositionCommand>(output_topic_, 10);
        sub_ = nh.subscribe(input_topic_, 10, &QuadPosCmdBridge::cmdCallback, this);

        ROS_INFO_STREAM("[quad_poscmd_bridge] listening on " << input_topic_ << ", publishing to " << output_topic_);
    }

private:
    void cmdCallback(const quadrotor_msgs::PositionCommand::ConstPtr &msg)
    {
        sunray_msgs::PositionCommand out;
        out.header = msg->header;
        out.position = msg->position;
        out.velocity = msg->velocity;
        out.acceleration = msg->acceleration;
        out.jerk = msg->jerk;
        out.angular_velocity = msg->angular_velocity;
        out.attitude = msg->attitude;
        out.thrust = msg->thrust;
        out.yaw = msg->yaw;
        out.yaw_dot = msg->yaw_dot;
        out.vel_norm = msg->vel_norm;
        out.acc_norm = msg->acc_norm;
        std::copy(msg->kx.begin(), msg->kx.end(), out.kx.begin());
        std::copy(msg->kv.begin(), msg->kv.end(), out.kv.begin());
        out.trajectory_id = msg->trajectory_id;
        out.trajectory_flag = msg->trajectory_flag;

        pub_.publish(out);
    }

    std::string input_topic_;
    std::string output_topic_;
    ros::Subscriber sub_;
    ros::Publisher pub_;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "quad_poscmd_bridge");
    QuadPosCmdBridge bridge;
    ros::spin();
    return 0;
}
