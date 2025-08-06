#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/CompressedImage.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <cmath>

ros::Publisher image_pub;

const int IMG_WIDTH = 1920;
const int IMG_HEIGHT = 920;
const float MAX_DEPTH = 10.0f;
const int RADIUS = 1;  // 1=3x3, 2=5x5 enlargement

// Transform from LiDAR to Camera (your calibration, inverted)
Eigen::Matrix4f getLidarToCameraTransform() {
    Eigen::Vector3f t(0.17492377758026123f, 0.42696768045425415f, 0.21263957023620605f);
    Eigen::Quaternionf q(
        -0.47829056399636555f,  // qw
        0.4747983439738259f,    // qx
        -0.5076392598599123f,   // qy
        0.536756029076789f      // qz
    );
    q.normalize();

    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3,3>(0,0) = q.toRotationMatrix();
    T.block<3,1>(0,3) = t;

    return T.inverse();  // Needed: transform from LiDAR → Camera
}

void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_lidar(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud_lidar);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cam(new pcl::PointCloud<pcl::PointXYZ>);
    Eigen::Matrix4f T = getLidarToCameraTransform();
    pcl::transformPointCloud(*cloud_lidar, *cloud_cam, T);

    cv::Mat depth_img = cv::Mat::zeros(IMG_HEIGHT, IMG_WIDTH, CV_32FC1);

    for (const auto& pt : cloud_cam->points) {
        float x = pt.x, y = pt.y, z = pt.z;
        float r = std::sqrt(x*x + y*y + z*z);
        if (r < 0.1f || r > MAX_DEPTH) continue;

        float theta = std::atan2(y, x);         // azimuth [-π, π]
        float phi = std::asin(z / r);           // elevation [-π/2, π/2]

        int px = static_cast<int>((theta + M_PI) / (2 * M_PI) * IMG_WIDTH);
        int py = static_cast<int>((M_PI / 2 - phi) / M_PI * IMG_HEIGHT);

        for (int dy = -RADIUS; dy <= RADIUS; ++dy) {
            for (int dx = -RADIUS; dx <= RADIUS; ++dx) {
                int u = px + dx;
                int v = py + dy;
                if (u >= 0 && u < IMG_WIDTH && v >= 0 && v < IMG_HEIGHT) {
                    float& current = depth_img.at<float>(v, u);
                    if (current == 0 || r < current) {
                        current = r;
                    }
                }
            }
        }
    }

    // Normalize and convert to 8-bit
    cv::Mat depth_u8;
    depth_img.convertTo(depth_u8, CV_8UC1, 255.0 / MAX_DEPTH);

    // Encode to JPEG
    std::vector<uint8_t> buffer;
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 90};
    cv::imencode(".jpg", depth_u8, buffer, params);

    sensor_msgs::CompressedImage out;
    out.header = msg->header;
    out.format = "jpeg";
    out.data = buffer;
    image_pub.publish(out);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_to_360depth_node");
    ros::NodeHandle nh;

    ros::Subscriber sub = nh.subscribe("/ouster/points", 1, cloudCallback);
    image_pub = nh.advertise<sensor_msgs::CompressedImage>("/depth_image_360/compressed", 1);

    ROS_INFO("✅ lidar_to_360depth_node started...");
    ros::spin();
    return 0;
}
