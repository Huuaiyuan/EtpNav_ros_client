import json
import os
import re
import time
import warnings
from collections import defaultdict
from typing import Any, Dict, List, Optional, Tuple

import jsonlines
import torch
import torch.nn.functional as F
import tqdm
from gym import Space
from gym.spaces import Box, Space, Discrete, Dict
from habitat import Config, logger
from habitat.utils.visualizations.utils import append_text_to_image
from vlnce_baselines.common.base_il_trainer import BaseVLNCETrainer
from habitat_baselines.common.baseline_registry import baseline_registry
from habitat_baselines.common.environments import get_env_class
from habitat_baselines.common.obs_transformers import (
    apply_obs_transforms_batch,
    apply_obs_transforms_obs_space,
    get_active_obs_transforms,
)
from habitat_baselines.common.tensorboard_utils import TensorboardWriter
from habitat_baselines.rl.ddppo.algo.ddp_utils import is_slurm_batch_job
from habitat_baselines.utils.common import batch_obs

from habitat_extensions.utils import generate_video, observations_to_image
from vlnce_baselines.common.aux_losses import AuxLosses
from vlnce_baselines.common.env_utils import construct_envs_auto_reset_false
from vlnce_baselines.common.utils import extract_instruction_tokens

import argparse
import os
import random

import numpy as np
import torch
from habitat import logger
from habitat_baselines.common.baseline_registry import baseline_registry

import habitat_extensions
import vlnce_baselines  
from vlnce_baselines.config.default import get_config
from vlnce_baselines.nonlearning_agents import (
    evaluate_agent,
    nonlearning_inference,
)
from vlnce_baselines.processor import *

import rospy
from sensor_msgs.msg import Image
from message_filters import Subscriber
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from collections import deque
import cv2
import csv

import shutil
import os

def clear_folder(folder_path):
    # Check if folder exists
    if os.path.exists(folder_path):
        # Remove all contents inside the folder
        for filename in os.listdir(folder_path):
            file_path = os.path.join(folder_path, filename)
            try:
                if os.path.isfile(file_path) or os.path.islink(file_path):
                    os.unlink(file_path)  # Remove file or symlink
                elif os.path.isdir(file_path):
                    shutil.rmtree(file_path)  # Remove directory and its contents
            except Exception as e:
                print(f'Failed to delete {file_path}. Reason: {e}')
    else:
        print("Folder does not exist.")


rgb_queue = deque(maxlen=10)
depth_queue = deque(maxlen=10)
odom_queue = deque(maxlen=10)
twist_pub = rospy.Publisher('cmd_vel_mux/input/teleop', Twist, queue_size=10)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--exp-config",
        type=str,
        required=True,
        help="path to config yaml containing info about experiment",
    )
    parser.add_argument(
        "opts",
        default=None,
        nargs=argparse.REMAINDER,
        help="Modify config options from command line",
    )

    csv_file_path = "saved_results/odom.csv"
    csv_file = open(csv_file_path, 'w', newline='')
    csv_file.close()
    
    # Example usage:
    # clear_folder('saved_results/depth/')
    # clear_folder('saved_results/rgb/')

    rospy.init_node('image_relocalization')
    rospy.Subscriber('/intel/color/image_rect_color', Odometry, action_callback)
    # rospy.Subscriber('/intel/depth/image_rect_raw', Image, depth_callback)
    
    # rospy.Subscriber('/intel/aligned_depth_to_color/image_raw', Image, depth_callback)
    # rospy.Subscriber("/odom", Odometry, odometry_callback)
    rospy.spin()

    # args = parser.parse_args()
    # run_exp(**vars(args))

# def rgb_callback(data):
#     # Convert ROS Image message to OpenCV format
#     # print("rgb")
#     global rgb_queue
#     rgb_queue.append(data)
#     # self.rgb_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
       

# def depth_callback(data):
#     # Convert ROS Image message to OpenCV format (16UC1 to float)
#     global depth_queue
#     depth_queue.append(data)
#     # depth = self.bridge.imgmsg_to_cv2(data, "16UC1")
#     # self.depth_image = depth.astype(np.float32) / 1000.0  # Convert to meters

def action_callback(data):
    action2command(action=data.data)
    # global odom_queue
    # odom_queue.append(data)


def action2command(action):
    if(action[0][0] == 1):
        twist_msg = Twist()
        twist_msg.linear.x = 0.15  # Linear velocity in the x-axis (forward)
        twist_msg.angular.z = 0.0  # Angular velocity around the z-axis (yaw rate)

        # distance = distance / 100
        duration = 0.25 / twist_msg.linear.x   # Calculate the duration to move
        duration = duration*1.3
        start_time = rospy.Time.now().to_sec()  # Get the current time to calculate the elapsed time
        # Move the distance
        rate = rospy.Rate(10)  # 10 Hz
        while not rospy.is_shutdown():
            current_time = rospy.Time.now().to_sec()
            elapsed_time = current_time - start_time
            
            if elapsed_time < duration:
                twist_pub.publish(twist_msg)
            else:
                # Stop the vehicle after the duration has passed
                twist_msg.linear.x = 0
                twist_pub.publish(twist_msg)
                break
            rate.sleep()

    elif(action[0][0] == 2):
        twist_msg = Twist()

        twist_msg.linear.x = 0.00  # Linear velocity in the x-axis (forward)
        twist_msg.angular.z = 0.35  # Angular velocity around the z-axis (yaw rate)
      
        rad = 15 / 57.2958
        duration = rad / twist_msg.angular.z   # Calculate the duration to move
        duration = duration*1.65

        start_time = rospy.Time.now().to_sec()  # Get the current time to calculate the elapsed time
        # move the angle
        rate = rospy.Rate(10)  # 10 Hz
        while not rospy.is_shutdown():
            current_time = rospy.Time.now().to_sec()
            elapsed_time = current_time - start_time
            
            if elapsed_time < duration:
                twist_pub.publish(twist_msg)
            else:
                # Stop the vehicle after the duration has passed
                twist_msg.angular.x = 0
                twist_pub.publish(twist_msg)
                break
            rate.sleep()
    elif(action[0][0] == 3):
        twist_msg = Twist()
     
        twist_msg.linear.x = 0.00  # Linear velocity in the x-axis (forward)
        twist_msg.angular.z = -0.35  # Angular velocity around the z-axis (yaw rate)

        rad = 15 / 57.2958
        duration = rad / twist_msg.angular.z   # Calculate the duration to move
        duration = duration*1.65

        start_time = rospy.Time.now().to_sec()  # Get the current time to calculate the elapsed time
        # move the angle
        rate = rospy.Rate(10)  # 10 Hz
        while not rospy.is_shutdown():
            current_time = rospy.Time.now().to_sec()
            elapsed_time = current_time - start_time
            
            if elapsed_time < duration:
                twist_pub.publish(twist_msg)
            else:
                # Stop the vehicle after the duration has passed
                twist_msg.angular.x = 0
                twist_pub.publish(twist_msg)
                break
            rate.sleep()

# def saveOdom(num, action):
#     last_odom = odom_queue[-1]
#     if(last_odom.header.stamp.to_sec() < (rospy.get_rostime().to_sec() - 0.8)):
#         return

#     position = last_odom.pose.pose.position
#     x, y, z = position.x, position.y, position.z

#     # Extract the orientation (quaternion)
#     orientation = last_odom.pose.pose.orientation
#     ox, oy, oz, ow = orientation.x, orientation.y, orientation.z, orientation.w

#     # Append pose data to list
#     # pose_data.append([x, y, z, ox, oy, oz, ow])
#     csv_file_path = "saved_results/odom.csv"
#     csv_file = open(csv_file_path, 'a', newline='')
#     writer = csv.writer(csv_file, delimiter=' ')
#     writer.writerow([str(num), x, y, z, ox, oy, oz, ow, str(action)])


if __name__ == "__main__":
    main()
