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
#include "ros_msg_utils.h"

class PointCloudTransformer {
public:
    PointCloudTransformer(ros::NodeHandle& nh) : nh_(nh) {
        nh.param<std::string>("input_point_topic",input_topic_, "pointcloud");
        nh.param<std::string>("output_point_topic",output_topic_, "pointcloud_world");
        nh.param<std::string>("odom_topic",odom_topic_, "odom");
        nh.param<std::string>("frame_id",frame_id_, "world");
        nh.param<std::string>("child_frame_id",child_frame_id_, "basel_link");
        nh.param<bool>("use_odom_stamp", use_odom_stamp_, true);

        ROS_INFO_STREAM("Input topic: "<<input_topic_);
        ROS_INFO_STREAM("Output topic: "<<output_topic_);
        ROS_INFO_STREAM("Odom topic: "<<odom_topic_);
        ROS_INFO_STREAM("Frame id: "<<frame_id_);
        ROS_INFO_STREAM("Child frame id: "<<child_frame_id_);
        ROS_INFO_STREAM("Use odom stamp: " << (use_odom_stamp_ ? "true" : "false"));

        odom_sub_ = nh_.subscribe(odom_topic_, 1, &PointCloudTransformer::odomCallback, this);
        // Create a ROS subscriber for the input point cloud
        sub_ = nh_.subscribe(input_topic_, 1, &PointCloudTransformer::cloudCallback, this);

        // Create a ROS publisher for the output point cloud
        pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1);
    }

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input) {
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
        pcl_ros::transformPointCloud(*cloud_in, *cloud_out, transform);

        pcl::toROSMsg(*cloud_out, cloud_publish);
        cloud_publish.header = input->header;
        cloud_publish.header.frame_id = frame_id_;

        if (use_odom_stamp_ && !last_odom_stamp_.isZero()) {
            cloud_publish.header.stamp = last_odom_stamp_;
        }

        pub_.publish(cloud_publish);
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg) {
        last_odom_stamp_ = odom_msg->header.stamp;
        transform.stamp_ = odom_msg->header.stamp;
        transform.frame_id_ = frame_id_;
        transform.child_frame_id_ = child_frame_id_;
        transform.setOrigin(tf::Vector3(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z));
        transform.setRotation(tf::Quaternion(odom_msg->pose.pose.orientation.x, odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z, odom_msg->pose.pose.orientation.w));
        // br_.sendTransform(transform);
    }

    void run() {
        tf::TransformListener listener(nh_);
        ros::Rate rate(10.0);
        ros::Duration(1.0).sleep();
        ros::spinOnce();
        ros::Duration(1.0).sleep();
        while (nh_.ok()) {
            // try {
            //     listener.lookupTransform(frame_id_, child_frame_id_, ros::Time(), transform_);
            // } catch (tf::TransformException ex) {
            //     ROS_WARN("%s", ex.what());
            // }

            ros::spinOnce();
            rate.sleep();
        }

        ros::spin();
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher pub_;
    ros::Subscriber odom_sub_;
    tf::TransformBroadcaster br_;
    tf::StampedTransform transform;
    ros::Publisher cmd_pub_;
    sunray_msgs::UAVControlCMD cmd_;

    std::string input_topic_;
    std::string output_topic_;
    std::string odom_topic_;
    std::string frame_id_;
    std::string child_frame_id_;

    bool use_odom_stamp_{true};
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