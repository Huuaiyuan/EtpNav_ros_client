// Copyright 2015 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <iostream>
#include <memory>
#include <utility>

// include ROS 1
#ifdef __clang__
# pragma clang diagnostic push
# pragma clang diagnostic ignored "-Wunused-parameter"
#endif
#include "ros/ros.h"
#include "std_msgs/String.h"
#ifdef __clang__
# pragma clang diagnostic pop
#endif

// include ROS 2
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <sensor_msgs/Image.h>              // ROS 1
#include <sensor_msgs/msg/image.hpp>        // ROS 2
// #include <qos_profiles.hpp>  // ROS 2 QoS profiles
#include <sensor_msgs/msg/compressed_image.hpp>

#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_pub;
// ros2_img = std::make_unique<sensor_msgs::msg::Image>();
double timestamp = 0;

void chatterCallback(const std_msgs::String::ConstPtr & ros1_msg)
{
  std::cout << "I heard: [" << ros1_msg->data << "]" << std::endl;

  auto ros2_msg = std::make_unique<std_msgs::msg::String>();
  ros2_msg->data = ros1_msg->data;
  std::cout << "Passing along: [" << ros2_msg->data << "]" << std::endl;
  pub->publish(std::move(ros2_msg));
}

void imageCallback(const sensor_msgs::ImageConstPtr & ros1_img)
{
  if(ros1_img->header.stamp.sec - timestamp < 1){
    return;
  }
  std::cout << "I heard: [" << ros1_img->header.stamp.sec << "]" << std::endl;

  // auto ros2_img = std::make_unique<sensor_msgs::msg::Image>();
  auto ros2_img = sensor_msgs::msg::Image();
  ros2_img.header.stamp.sec = ros1_img->header.stamp.sec;
  ros2_img.header.stamp.nanosec = ros1_img->header.stamp.nsec;
  ros2_img.header.frame_id = ros1_img->header.frame_id;

  // Copy image fields
  ros2_img.height = ros1_img->height;
  ros2_img.width = ros1_img->width;
  ros2_img.encoding = ros1_img->encoding;
  ros2_img.is_bigendian = ros1_img->is_bigendian;
  ros2_img.step = ros1_img->step;
  ros2_img.data = ros1_img->data;

  timestamp = ros1_img->header.stamp.sec;
  // Copy header
  // ros2_img->header.stamp.sec = ros1_img->header.stamp.sec;
  // ros2_img->header.stamp.nanosec = ros1_img->header.stamp.nsec;
  // ros2_img->header.frame_id = ros1_img->header.frame_id;

  // // Copy image fields
  // ros2_img->height = ros1_img->height;
  // ros2_img->width = ros1_img->width;
  // ros2_img->encoding = ros1_img->encoding;
  // ros2_img->is_bigendian = ros1_img->is_bigendian;
  // ros2_img->step = ros1_img->step;
  // ros2_img->data = ros1_img->data;

  image_pub->publish(std::move(ros2_img));


  // cv_bridge::CvImageConstPtr cv_ptr;
  // try {
  //     cv_ptr = cv_bridge::toCvShare(ros1_img, ros1_img->encoding);
  // } catch (cv_bridge::Exception& e) {
  //     RCLCPP_ERROR(rclcpp::get_logger("bridge"), "cv_bridge exception: %s", e.what());
  //     return;
  // }

  // std::vector<uint8_t> compressed_data;
  // std::vector<int> compression_params = {cv::IMWRITE_JPEG_QUALITY, 90};
  // cv::imencode(".jpg", cv_ptr->image, compressed_data, compression_params);

  // // Create ROS 2 CompressedImage message
  // sensor_msgs::msg::CompressedImage ros2_img_compressed;
  // ros2_img_compressed.header.stamp.sec = ros1_img->header.stamp.sec;
  // ros2_img_compressed.header.stamp.nanosec = ros1_img->header.stamp.nsec;
  // ros2_img_compressed.header.frame_id = ros1_img->header.frame_id;
  // ros2_img_compressed.format = "jpeg";
  // ros2_img_compressed.data = std::move(compressed_data);

  // // Publish it
  // compressed_image_pub->publish(ros2_img_compressed);



  auto ros2_msg2 = std::make_unique<std_msgs::msg::String>();
  ros2_msg2->data = ros1_img->header.frame_id;
  std::cout << "Passing along: [" << ros2_msg2->data << "]" << std::endl;
  pub->publish(std::move(ros2_msg2));

  std::cout <<"image size: " << ros2_img.height << " , " << ros2_img.width << std::endl;
}


void compressedImageCallback(const sensor_msgs::CompressedImageConstPtr& ros1_msg)
{
  if(ros1_msg->header.stamp.sec - timestamp < 0.5){
    return;
  }

  std::cout << "I heard: [" << ros1_msg->header.stamp.sec << "]" << std::endl;


  sensor_msgs::msg::CompressedImage ros2_msg;
  // Copy header
  ros2_msg.header.stamp.sec = ros1_msg->header.stamp.sec;
  ros2_msg.header.stamp.nanosec = ros1_msg->header.stamp.nsec;
  ros2_msg.header.frame_id = ros1_msg->header.frame_id;
  // Copy fields
  ros2_msg.format = ros1_msg->format;
  ros2_msg.data = ros1_msg->data;

  compressed_image_pub->publish(ros2_msg);


  auto ros2_msg2 = std::make_unique<std_msgs::msg::String>();
  ros2_msg2->data = ros1_msg->header.frame_id;
  std::cout << "Passing along: [" << ros2_msg2->data << "]" << std::endl;
  pub->publish(std::move(ros2_msg2));

  timestamp = ros1_msg->header.stamp.sec;

}



int main(int argc, char * argv[])
{
  // ROS 2 node and publisher
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("talker");
  pub = node->create_publisher<std_msgs::msg::String>("chatter", 10);
  // image_pub = node->create_publisher<sensor_msgs::msg::Image>("/thetaZ/image_raw_ros2", 10);
  image_pub = node->create_publisher<sensor_msgs::msg::Image>("/thetaZ/image_raw_ros2", 
    rclcpp::SensorDataQoS());
  compressed_image_pub = node->create_publisher<sensor_msgs::msg::CompressedImage>("/thetaZ/image_ros2/compressed", 10);
  // ROS 1 node and subscriber
  ros::init(argc, argv, "listener");
  ros::NodeHandle n;
  // ros::Subscriber sub = n.subscribe("/thetaZ/image_raw", 10, imageCallback);
  
  ros::Subscriber sub = n.subscribe("/thetaZ/image_raw_comp/compressed", 10, compressedImageCallback);
  std::cout << "Starting ROS 1 to ROS 2 bridge..." << std::endl;

  // Start ROS 2 spinning in a separate thread
  std::thread ros2_thread([&node]() {
    rclcpp::spin(node);
  });

  // Use AsyncSpinner for ROS 1
  ros::AsyncSpinner spinner(1);
  spinner.start();

  ros2_thread.join();
  rclcpp::shutdown();
  return 0;
}
