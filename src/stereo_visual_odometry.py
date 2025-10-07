#!/usr/bin/python3

import rospy
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import cv2
 
'''
This is a template structure for SVO. 
This will NOT work as is and requires modifications to work.
You may choose to use this or create your own structure.
'''

class StereoVisualOdometry:
    def __init__(self):
        rospy.init_node("stereo_visual_odometry_node", anonymous=True)
        self.bridge = CvBridge()
        self.left_img_sub = rospy.Subscriber(
            "/car_1/camera/left/image_raw", Image, self.left_img_callback
        )
        self.right_img_sub = rospy.Subscriber(
            "/car_1/camera/right/image_raw", Image, self.right_img_callback
        )
        self.odom_pub = rospy.Publisher("/car_1/odom", Odometry, queue_size=10)

    def left_img_callback(self, data):
        left_img = self.bridge.imgmsg_to_cv2(data, "bgr8")
        left_gray = cv2.cvtColor(left_img, cv2.COLOR_BGR2GRAY)

    def right_img_callback(self, data):
        right_img = self.bridge.imgmsg_to_cv2(data, "bgr8")
        right_gray = cv2.cvtColor(right_img, cv2.COLOR_BGR2GRAY)

    def detect_features(self, img):
        pass

    def track_features(self, prev_img, curr_img, prev_pts):
        pass

    def compute_odometry(self, prev_img, curr_img):
        pass

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == "__main__":
    svo = StereoVisualOdometry()
    try:
        svo.run()
    except rospy.ROSInterruptException:
        pass
