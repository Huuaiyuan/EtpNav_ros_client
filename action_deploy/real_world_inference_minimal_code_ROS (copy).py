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
import rospy
import math
from std_msgs.msg import String

twist_pub = rospy.Publisher('cmd_vel_mux/input/teleop', Twist, queue_size=10)

pre_x, pre_y = 0, 0  # Initialize previous coordinates

def parse_command(data):
    parts = data.data.split(",")  # Assuming data is a std_msgs/String message
    if len(parts) != 4:
        rospy.logwarn("Unexpected format: %s", data.data)
        return None, None, None, None

    command = parts[0].strip()
    try:
        x = float(parts[1].strip())
        y = float(parts[2].strip())
        z = float(parts[3].strip())
        return command, x, y, z
    except ValueError:
        rospy.logwarn("Could not convert numbers in: %s", data.data)
        return None, None, None, None



def get_signed_turn_angle_deg(v1, v2):
    # Unpack
    x1, y1 = v1
    x2, y2 = v2

    # Compute dot and cross products
    dot = x1 * x2 + y1 * y2
    cross = x1 * y2 - y1 * x2

    # Compute angle in radians, then convert to degrees
    angle_rad = math.atan2(cross, dot)
    angle_deg = math.degrees(angle_rad)

    return angle_deg  # Positive: left, Negative: right

def callback(data):
    command, x, z, y = parse_command(data)
    if command is not None:
        rospy.loginfo("Command: %s | x: %.2f | y: %.2f | z: %.2f", command, x, y, z)
        # You can now use command, x, y, z for further processing
    v1 = [pre_x, pre_y]      # Facing right
    v2 = [x, y]      # Goal is straight up

    angle = get_signed_turn_angle_deg(v1, v2)
    print(f"Turn angle: {angle:.2f} degrees")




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


def main():
    rospy.init_node('string_parser_node')
    rospy.Subscriber("/your_topic", String, callback)
    rospy.spin()