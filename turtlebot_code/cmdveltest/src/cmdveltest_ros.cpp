#include <iostream>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <ros/console.h>
#include<unistd.h>
using namespace std;


#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/image_encodings.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <iostream>
#include <string>

using namespace std;
using namespace sensor_msgs;
using namespace message_filters;

cv::Mat image_get;
double  img_rec_time;
double  last_img_rec_time;
int num =145;
const cv::Mat K = ( cv::Mat_<double>( 3,3 ) << 1197.0, 0.8476,  717.7302, 0.0, 1197.1, 562.6979, 0.0, 0.0, 1.0 );
const cv::Mat D = ( cv::Mat_<double>( 5,1 ) << -0.3979, 0.2332,-0.00057335, 0.00052127, -0.1001 );
void image_comp_callback( const sensor_msgs::ImageConstPtr &msg );

void image_comp_callback( const sensor_msgs::ImageConstPtr &msg )
{
    cv_bridge::CvImagePtr cv_ptr_compressed = cv_bridge::toCvCopy( msg, sensor_msgs::image_encodings::BGR8 );
    img_rec_time = msg->header.stamp.toSec();
    std::cout << std::setprecision(16) << img_rec_time << std::endl;

    image_get = cv_ptr_compressed->image;

    // k = np.array([
    //         [1197.0, 0.8476,  717.7302],
    //         [0.0, 1197.1, 562.6979],
    //         [0, 0, 1]
    //     ])
    //     d = np.array([-0.3979, 0.2332,-0.00057335, 0.00052127, -0.1001])

    // cv::Mat UndistortImage;
    // cv::undistort(image_get, UndistortImage, K, D, K);

    if((img_rec_time - last_img_rec_time) < 1){
        return;
    }

    cv_ptr_compressed->image.release();
    std::string image_name = "/home/huaiyuan/Downloads/EurocMAV_dataset/images/" + to_string(num) + ".jpg" ;
    cv::imwrite(image_name, image_get);
    last_img_rec_time = img_rec_time;
    num++;
    // std::string image_name_undistort = "/home/huaiyuan/imgs/undistort/" + to_string(img_rec_time) + ".jpg" ;
    // cv::imwrite(image_name_undistort, UndistortImage);

    return;
}

int main(int argc, char **argv){
    ros::init(argc, argv, "cmdveltest");
    ros::NodeHandle m_ros_node_handle;

    std::string IMAGE_topic_compressed;
    IMAGE_topic_compressed = "/cam0/image_raw";
    
    // sub_img_comp = m_ros_node_handle.subscribe(IMAGE_topic_compressed.c_str(), 1000000, image_comp_callback, this, ros::TransportHints().tcpNoDelay());
    ros::Subscriber sub_img_comp = m_ros_node_handle.subscribe(IMAGE_topic_compressed.c_str(), 1000000, image_comp_callback);

    ros::spin();
    return 0;
}
 
 
 
 
 
int main(int argc,char** argv)
{
    ros::init(argc, argv, "cmdveltest");
    ros::NodeHandle cmdh;
    ros::Publisher cmdpub= cmdh.advertise<geometry_msgs::Twist>("cmd_vel_mux/input/teleop", 1, true);;
    ros::Rate r(60);
    double secs_start = ros::Time::now().toSec();
    while(1){
        geometry_msgs::Twist twist;
        geometry_msgs::Vector3 linear;
        linear.x=0.1;
        linear.y=0;
        linear.z=0;
        geometry_msgs::Vector3 angular;
        angular.x=0;
        angular.y=0;
        //直行
        angular.z=0;
        //转圈
        //angular.z=-0.5;
        twist.linear=linear;
        twist.angular=angular;

        cmdpub.publish(twist);
        cout<<"hello"<<endl;
        // ros::spinOnce();
        //r.sleep();
        if((ros::Time::now().toSec() - secs_start) > 10){
        	return 0;
        }
        sleep(1);
    }
    return 0;
}

