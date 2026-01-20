#include <ros/ros.h>
#include <ros/console.h>
// PCL specific includes
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/filter_indices.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_ros/transforms.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include "ros_msg_utils.h"

class PointCloudTransformer {
public:
    PointCloudTransformer(ros::NodeHandle& nh) : nh_(nh) {
        nh.param<std::string>("input_point_topic",input_topic_, "pointcloud");
        nh.param<std::string>("output_point_topic",output_topic_, "pointcloud_world");
        nh.param<std::string>("odom_topic",odom_topic_, "odom");
        nh.param<std::string>("frame_id",frame_id_, "world");
        nh.param<std::string>("child_frame_id",child_frame_id_, "base_link");
        nh.param<bool>("use_odom_stamp", use_odom_stamp_, true);
        nh.param<bool>("sync_with_odom", sync_with_odom_, true);
        nh.param<int>("sync_queue_size", sync_queue_size_, 100);
        nh.param<double>("sync_slop", sync_slop_, 0.2);

        ROS_INFO_STREAM("Input topic: "<<input_topic_);
        ROS_INFO_STREAM("Output topic: "<<output_topic_);
        ROS_INFO_STREAM("Odom topic: "<<odom_topic_);
        ROS_INFO_STREAM("Frame id: "<<frame_id_);
        ROS_INFO_STREAM("Child frame id: "<<child_frame_id_);
        ROS_INFO_STREAM("Use odom stamp: " << (use_odom_stamp_ ? "true" : "false"));
        ROS_INFO_STREAM("Sync with odom: " << (sync_with_odom_ ? "true" : "false"));
        if (sync_with_odom_) {
            ROS_INFO_STREAM("Sync queue size: " << sync_queue_size_);
            ROS_INFO_STREAM("Sync slop (s): " << sync_slop_);
        }

        // Create a ROS publisher for the output point cloud
        pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1);

        if (sync_with_odom_) {
            cloud_sub_sync_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh_, input_topic_, 50));
            odom_sub_sync_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(nh_, odom_topic_, 200));

            sync_.reset(new message_filters::Synchronizer<SyncPolicy>(SyncPolicy(sync_queue_size_), *cloud_sub_sync_, *odom_sub_sync_));
            sync_->setMaxIntervalDuration(ros::Duration(sync_slop_));
            sync_->registerCallback(boost::bind(&PointCloudTransformer::syncedCallback, this, _1, _2));
        } else {
            odom_sub_ = nh_.subscribe(odom_topic_, 50, &PointCloudTransformer::odomCallback, this);
            sub_ = nh_.subscribe(input_topic_, 10, &PointCloudTransformer::cloudCallback, this);
        }
    }

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input) {
        if (!has_transform_) {
            ROS_WARN_THROTTLE(2.0, "point_cloud_transform: waiting for odom/transform...");
            return;
        }
        publishTransformedCloud(input, transform_, last_odom_stamp_);
    }

    void syncedCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg,
                        const nav_msgs::OdometryConstPtr& odom_msg) {
        tf::StampedTransform tf_stamped;
        tf_stamped.stamp_ = odom_msg->header.stamp;
        tf_stamped.frame_id_ = frame_id_;
        tf_stamped.child_frame_id_ = child_frame_id_;
        tf_stamped.setOrigin(tf::Vector3(odom_msg->pose.pose.position.x,
                                         odom_msg->pose.pose.position.y,
                                         odom_msg->pose.pose.position.z));
        tf_stamped.setRotation(tf::Quaternion(odom_msg->pose.pose.orientation.x,
                                              odom_msg->pose.pose.orientation.y,
                                              odom_msg->pose.pose.orientation.z,
                                              odom_msg->pose.pose.orientation.w));

        // Keep latest for debugging / optional fallback behavior.
        transform_ = tf_stamped;
        last_odom_stamp_ = odom_msg->header.stamp;
        has_transform_ = true;

        publishTransformedCloud(cloud_msg, tf_stamped, odom_msg->header.stamp);
    }

    void publishTransformedCloud(const sensor_msgs::PointCloud2ConstPtr& input,
                                 const tf::StampedTransform& tf_stamped,
                                 const ros::Time& odom_stamp) {
        // Always output XYZI (Air-FAR expects intensity; if missing we fill 0).
        pcl::PCLPointCloud2 pcl_pc2;
        pcl_conversions::toPCL(*input, pcl_pc2);
        const bool has_intensity = (pcl::getFieldIndex(pcl_pc2, "intensity") >= 0);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZI>);
        if (has_intensity) {
            pcl::fromPCLPointCloud2(pcl_pc2, *cloud_in);
        } else {
            pcl::PointCloud<pcl::PointXYZ> cloud_xyz;
            pcl::fromPCLPointCloud2(pcl_pc2, cloud_xyz);
            cloud_in->clear();
            cloud_in->reserve(cloud_xyz.size());
            for (const auto& p : cloud_xyz.points) {
                pcl::PointXYZI q;
                q.x = p.x;
                q.y = p.y;
                q.z = p.z;
                q.intensity = 0.0f;
                cloud_in->push_back(q);
            }
            cloud_in->width = cloud_xyz.width;
            cloud_in->height = cloud_xyz.height;
            cloud_in->is_dense = cloud_xyz.is_dense;
            ROS_WARN_THROTTLE(5.0, "point_cloud_transform: input has no intensity; filling intensity=0.");
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_out(new pcl::PointCloud<pcl::PointXYZI>);
        pcl_ros::transformPointCloud(*cloud_in, *cloud_out, tf_stamped);

        pcl::toROSMsg(*cloud_out, cloud_publish);
        cloud_publish.header = input->header;
        cloud_publish.header.frame_id = frame_id_;

        if (use_odom_stamp_ && !odom_stamp.isZero()) {
            cloud_publish.header.stamp = odom_stamp;
        }

        pub_.publish(cloud_publish);
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg) {
        last_odom_stamp_ = odom_msg->header.stamp;
        transform_.stamp_ = odom_msg->header.stamp;
        transform_.frame_id_ = frame_id_;
        transform_.child_frame_id_ = child_frame_id_;
        transform_.setOrigin(tf::Vector3(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z));
        transform_.setRotation(tf::Quaternion(odom_msg->pose.pose.orientation.x, odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z, odom_msg->pose.pose.orientation.w));
        has_transform_ = true;
        // br_.sendTransform(transform);
    }

    void run() {
        ros::spin();
    }

private:
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry>;

    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher pub_;
    ros::Subscriber odom_sub_;
    tf::TransformBroadcaster br_;
    tf::StampedTransform transform_;
    bool has_transform_{false};

    std::unique_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub_sync_;
    std::unique_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_sync_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    ros::Publisher cmd_pub_;
    sunray_msgs::UAVControlCMD cmd_;

    std::string input_topic_;
    std::string output_topic_;
    std::string odom_topic_;
    std::string frame_id_;
    std::string child_frame_id_;

    bool use_odom_stamp_{true};
    bool sync_with_odom_{true};
    int sync_queue_size_{30};
    double sync_slop_{0.05};
    ros::Time last_odom_stamp_;

    sensor_msgs::PointCloud2 cloud_publish;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "point_cloud_transform");
    ros::NodeHandle nh("~");
    PointCloudTransformer transformer(nh);
    transformer.run();
    return 0;
}