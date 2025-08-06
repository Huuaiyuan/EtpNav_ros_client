#!/usr/bin/env python

import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
from datetime import datetime

class PanoSplitter:
    def __init__(self):
        self.bridge = CvBridge()
        self.output_dir = "/home/huaiyuan/catkin_theta_ws/src/theta_driver-ros/pano_slices/"
        os.makedirs(self.output_dir, exist_ok=True)

        self.image_topic = rospy.get_param("~image_topic", "/thetaZ/image_raw")
        self.num_slices = rospy.get_param("~num_slices", 12)

        rospy.Subscriber(self.image_topic, Image, self.callback, queue_size=1)
        rospy.loginfo("✅ PanoSplitter initialized, waiting for image on {}".format(self.image_topic))

        self.frame_count = 0

    def callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logerr("cv_bridge conversion failed: {}".format(e))
            return

        height, width, _ = cv_image.shape
        pixels_per_degree = width / 360.0
        slice_width = int(pixels_per_degree * 90)
        new_height = slice_width

        # Save the panoramic image
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        pano_filename = os.path.join(
            self.output_dir,
            "frame{:06d}_pano_{}.png".format(self.frame_count, timestamp)
        )
        cv2.imwrite(pano_filename, cv_image)

        # Calculate vertical crop indices
        if new_height > height:
            rospy.logerr("Error: computed crop height {} exceeds image height {}.".format(new_height, height))
            return

        y_start = (height - new_height) // 2
        y_end = y_start + new_height

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        for i in range(12):
            center_deg = i * 30
            center_px = int(center_deg * pixels_per_degree)

            start_x = center_px - slice_width // 2
            end_x = center_px + slice_width // 2

            if start_x < 0 or end_x > width:
                # Handle wrap-around
                slice_img = np.hstack([
                    cv_image[y_start:y_end, start_x % width:],
                    cv_image[y_start:y_end, :end_x % width]
                ])
            else:
                slice_img = cv_image[y_start:y_end, start_x:end_x]

            filename = os.path.join(
                self.output_dir,
                "frame{:06d}_center{:03d}_{}.png".format(self.frame_count, center_deg, timestamp)
            )
            cv2.imwrite(filename, slice_img)

        rospy.loginfo("✅ Frame {} processed: 12 1:1 slices saved.".format(self.frame_count))
        self.frame_count += 1

if __name__ == "__main__":
    rospy.init_node("pano_splitter")
    splitter = PanoSplitter()
    rospy.spin()
