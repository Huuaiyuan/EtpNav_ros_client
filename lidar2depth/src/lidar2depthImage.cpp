#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/CompressedImage.h>
#include <cv_bridge/cv_bridge.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include <camera/create_camera.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl_ros/point_cloud.h>
#include <limits>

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

    return T.inverse();  // LiDAR → Camera
}

class DepthImageNode {
public:
    DepthImageNode(ros::NodeHandle& nh)
    {
        // Load camera model parameters from ROS params or hardcode here
        std::string camera_model = "equirectangular";
        std::vector<double> intrinsics{1920,960,};
        std::vector<double> distortion_coeffs{/* ... fill with your values ... */};
        proj = camera::create_camera(camera_model, intrinsics, distortion_coeffs);

        // width = proj->image_width();
        // height = proj->image_height();
        width = 1920;
        height = 960;

        T_lidar_cam = getLidarToCameraTransform();

        sub = nh.subscribe("/ouster/points", 1, &DepthImageNode::cloudCallback, this);
        pub_compressed = nh.advertise<sensor_msgs::CompressedImage>("/ouster/depth_image/compressed", 1);
    }

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg)
    {
        // std::cout << "revice "<< msg->header.
        std::cout << "I heard: [" << msg->header.stamp.sec << "]" << std::endl;
        
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *cloud);

        cv::Mat depth_img(height, width, CV_32FC1, cv::Scalar(0));
        std::vector<float> depth_buffer(width * height, std::numeric_limits<float>::max());

        for (const auto& pt : cloud->points) {
            Eigen::Vector4f p_lidar(pt.x, pt.y, pt.z, 1.0f);
            Eigen::Vector4f p_cam = T_lidar_cam * p_lidar;
            Eigen::Vector3d p_cam3(p_cam.x(), p_cam.y(), p_cam.z());

            Eigen::Vector2d uv = proj->project(p_cam3);
            int x = static_cast<int>(uv.x());
            int y = static_cast<int>(uv.y());
            if (x >= 0 && x < width && y >= 0 && y < height) {
                float depth = static_cast<float>(p_cam3.norm());
                int idx = y * width + x;
                if (depth < depth_buffer[idx]) {
                    depth_buffer[idx] = depth;
                    depth_img.at<float>(y, x) = depth;
                }
            }
        }

        // Convert depth image to 16-bit unsigned for PNG compression
        // double max_depth = 15.0; // Set your max expected depth (meters)
        // cv::Mat depth_img_16u;
        // depth_img.convertTo(depth_img_16u, CV_16UC1, 65535.0 / max_depth);

        // // Encode as PNG
        // std::vector<uchar> buf;
        // cv::imencode(".png", depth_img_16u, buf);

        // Publish as sensor_msgs/CompressedImage
        // sensor_msgs::CompressedImage out_msg;
        // out_msg.header = msg->header;
        // out_msg.format = "png";
        // out_msg.data = buf;
        // pub_compressed.publish(out_msg);

        // std::cout << "Sending out compressed depth image " << std::endl;

        // cv::Mat depth_img_16u;
        // depth_img.convertTo(depth_img_16u, CV_16UC1, 65535.0 / max_depth);

        cv::Mat depth_mm;
        depth_img.convertTo(depth_mm, CV_16UC1, 1000.0);  // 1 m = 1000 mm

        // Encode as PNG (lossless)
        std::vector<uint8_t> buffer;
        std::vector<int> params = {cv::IMWRITE_PNG_COMPRESSION, 3};  // 0 = no compression, 9 = max
        cv::imencode(".png", depth_mm, buffer, params);

        // Create and publish ROS CompressedImage
        sensor_msgs::CompressedImage out_msg;
        out_msg.header = msg->header;
        out_msg.format = "png";  // <- important
        out_msg.data = buffer;

        pub_compressed.publish(out_msg);

        // Save the image offline
        cv::imwrite("/home/huaiyuan/catkin_lidar2depth_pano/src/lidar2depth/depth_image.png", depth_mm); // Change path/filename as needed
        double min_val, max_val;
        cv::minMaxLoc(depth_img, &min_val, &max_val);
        std::cout << "max depth: " << max_val << std::endl;

        cv::minMaxLoc(depth_mm, &min_val, &max_val);
        std::cout << "max depth (mm): " << max_val << std::endl;
        
    }

private:
    ros::Subscriber sub;
    ros::Publisher pub_compressed;
    camera::GenericCameraBase::ConstPtr proj;
    int width, height;
    Eigen::Matrix4f T_lidar_cam;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "depth_image_node");
    ros::NodeHandle nh("~");
    DepthImageNode node(nh);
    ros::spin();
    return 0;
}