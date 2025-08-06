// Add this to your existing dual ROS 1/2 bridge code
// It bridges a ROS 1 sensor_msgs::PointCloud2 to ROS 2 sensor_msgs::msg::PointCloud2

#include <sensor_msgs/PointCloud2.h>               // ROS 1
#include <sensor_msgs/msg/point_cloud2.hpp>       // ROS 2
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_pub_ros2;

void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& ros1_cloud)
{
  // Convert ROS 1 msg to PCL PointCloud
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(*ros1_cloud, *pcl_cloud);

  // Convert back to ROS 2 msg
  sensor_msgs::msg::PointCloud2 ros2_cloud;
  pcl::toROSMsg(*pcl_cloud, ros2_cloud);

  // Transfer header
  ros2_cloud.header.stamp.sec = ros1_cloud->header.stamp.sec;
  ros2_cloud.header.stamp.nanosec = ros1_cloud->header.stamp.nsec;
  ros2_cloud.header.frame_id = ros1_cloud->header.frame_id;

  pcl_pub_ros2->publish(ros2_cloud);
}

int main(int argc, char * argv[])
{
  // ROS 2 node setup
  rclcpp::init(argc, argv);
  auto ros2_node = rclcpp::Node::make_shared("ros1_to_ros2_bridge");
  pcl_pub_ros2 = ros2_node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_ros2", 10);

  // ROS 1 node setup
  ros::init(argc, argv, "ros1_cloud_listener");
  ros::NodeHandle nh_ros1;
  ros::Subscriber pcl_sub_ros1 = nh_ros1.subscribe("/cloud_ros1", 10, pointCloudCallback);

  std::thread ros2_spin([&]() {
    rclcpp::spin(ros2_node);
  });

  ros::spin();

  ros2_spin.join();
  rclcpp::shutdown();
  return 0;
}