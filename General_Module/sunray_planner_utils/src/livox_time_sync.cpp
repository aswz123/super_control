#include <ros/ros.h>

#include <boost/bind/bind.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

class LivoxTimeSync {
public:
    explicit LivoxTimeSync(ros::NodeHandle &nh) : nh_(nh) {
        nh_.param<std::string>("imu_in", imu_in_, std::string("/uav1/livox/imu"));
        nh_.param<std::string>("lidar_in", lidar_in_, std::string("/uav1/livox/lidar"));
        nh_.param<std::string>("imu_out", imu_out_, std::string("/uav1/livox/imu_sync"));
        nh_.param<std::string>("lidar_out", lidar_out_, std::string("/uav1/livox/lidar_sync"));

        nh_.param<bool>("override_imu_stamp_with_ros_time", override_imu_stamp_with_ros_time_, false);
        nh_.param<bool>("override_lidar_stamp_with_ros_time", override_lidar_stamp_with_ros_time_, false);
        nh_.param<bool>("publish_imu", publish_imu_, true);
        nh_.param<bool>("publish_lidar", publish_lidar_, true);

        nh_.param<int>("sync_queue_size", sync_queue_size_, 200);
        nh_.param<double>("sync_slop", sync_slop_, 0.02);

        nh_.param<std::string>("sync_stamp_source", sync_stamp_source_, std::string("imu"));
        nh_.param<bool>("enforce_monotonic_stamp", enforce_monotonic_stamp_, true);

        if (publish_imu_) {
            imu_pub_ = nh_.advertise<sensor_msgs::Imu>(imu_out_, 200);
        }
        if (publish_lidar_) {
            lidar_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(lidar_out_, 10);
        }

        imu_sub_.reset(new message_filters::Subscriber<sensor_msgs::Imu>(nh_, imu_in_, 200));
        lidar_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh_, lidar_in_, 50));

        sync_.reset(new message_filters::Synchronizer<SyncPolicy>(SyncPolicy(sync_queue_size_), *imu_sub_, *lidar_sub_));
        sync_->setMaxIntervalDuration(ros::Duration(sync_slop_));
        sync_->registerCallback(boost::bind(&LivoxTimeSync::syncedCallback, this, boost::placeholders::_1, boost::placeholders::_2));

        ROS_INFO_STREAM("livox_time_sync: imu_in=" << imu_in_ << " lidar_in=" << lidar_in_);
        ROS_INFO_STREAM("livox_time_sync: imu_out=" << imu_out_ << " lidar_out=" << lidar_out_);
        ROS_INFO_STREAM("livox_time_sync: publish_imu=" << (publish_imu_ ? "true" : "false")
                                                        << " publish_lidar=" << (publish_lidar_ ? "true" : "false"));
        ROS_INFO_STREAM("livox_time_sync: sync_queue_size=" << sync_queue_size_ << " sync_slop=" << sync_slop_ << "s");
        ROS_INFO_STREAM("livox_time_sync: sync_stamp_source=" << sync_stamp_source_);
        ROS_INFO_STREAM("livox_time_sync: override_imu_stamp_with_ros_time=" << (override_imu_stamp_with_ros_time_ ? "true" : "false"));
        ROS_INFO_STREAM("livox_time_sync: override_lidar_stamp_with_ros_time=" << (override_lidar_stamp_with_ros_time_ ? "true" : "false"));
    }

private:
    static ros::Time clampMonotonic(const ros::Time &t, ros::Time &last) {
        if (last.isZero()) {
            last = t;
            return t;
        }
        if (t <= last) {
            // bump by 1ns to keep strictly increasing
            last = ros::Time(last.toNSec() + 1);
            return last;
        }
        last = t;
        return t;
    }

    void syncedCallback(const sensor_msgs::ImuConstPtr &imu_msg,
                        const sensor_msgs::PointCloud2ConstPtr &lidar_msg) {
        ros::Time sync_stamp;
        if (override_imu_stamp_with_ros_time_ || override_lidar_stamp_with_ros_time_) {
            sync_stamp = ros::Time::now();
        } else {
            if (sync_stamp_source_ == "lidar") {
                sync_stamp = lidar_msg->header.stamp;
            } else {
                // default: imu
                sync_stamp = imu_msg->header.stamp;
            }
        }

        if (enforce_monotonic_stamp_) {
            sync_stamp = clampMonotonic(sync_stamp, last_sync_stamp_);
        } else {
            last_sync_stamp_ = sync_stamp;
        }

        if (publish_imu_) {
            sensor_msgs::Imu imu_out = *imu_msg;
            imu_out.header.stamp = sync_stamp;
            imu_pub_.publish(imu_out);
        }

        if (publish_lidar_) {
            // IMPORTANT: keep as PointCloud2, only change stamp.
            sensor_msgs::PointCloud2 lidar_out = *lidar_msg;
            lidar_out.header.stamp = sync_stamp;
            lidar_pub_.publish(lidar_out);
        }
    }

private:
    ros::NodeHandle nh_;

    using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::Imu, sensor_msgs::PointCloud2>;
    std::unique_ptr<message_filters::Subscriber<sensor_msgs::Imu>> imu_sub_;
    std::unique_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> lidar_sub_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    ros::Publisher imu_pub_;
    ros::Publisher lidar_pub_;

    std::string imu_in_;
    std::string lidar_in_;
    std::string imu_out_;
    std::string lidar_out_;

    bool override_imu_stamp_with_ros_time_{false};
    bool override_lidar_stamp_with_ros_time_{false};

    bool publish_imu_{true};
    bool publish_lidar_{true};

    int sync_queue_size_{200};
    double sync_slop_{0.02};
    std::string sync_stamp_source_{"imu"};

    bool enforce_monotonic_stamp_{true};

    ros::Time last_sync_stamp_;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "livox_time_sync");
    ros::NodeHandle nh("~");
    LivoxTimeSync node(nh);
    ros::spin();
    return 0;
}
