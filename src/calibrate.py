#!/usr/bin/env python3
import glob
import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from std_msgs.msg import String

def create_obj_points():
    obj_points = np.zeros((44, 3), np.float32)
    obj_points[0] = (0, 0, 0)
    obj_points[1] = (0, 72, 0)
    obj_points[2] = (0, 144, 0)
    obj_points[3] = (0, 216, 0)
    obj_points[4] = (36, 36, 0)
    obj_points[5] = (36, 108, 0)
    obj_points[6] = (36, 180, 0)
    obj_points[7] = (36, 252, 0)
    obj_points[8] = (72, 0, 0)
    obj_points[9] = (72, 72, 0)
    obj_points[10] = (72, 144, 0)
    obj_points[11] = (72, 216, 0)
    obj_points[12] = (108, 36, 0)
    obj_points[13] = (108, 108, 0)
    obj_points[14] = (108, 180, 0)
    obj_points[15] = (108, 252, 0)
    obj_points[16] = (144, 0, 0)
    obj_points[17] = (144, 72, 0)
    obj_points[18] = (144, 144, 0)
    obj_points[19] = (144, 216, 0)
    obj_points[20] = (180, 36, 0)
    obj_points[21] = (180, 108, 0)
    obj_points[22] = (180, 180, 0)
    obj_points[23] = (180, 252, 0)
    obj_points[24] = (216, 0, 0)
    obj_points[25] = (216, 72, 0)
    obj_points[26] = (216, 144, 0)
    obj_points[27] = (216, 216, 0)
    obj_points[28] = (252, 36, 0)
    obj_points[29] = (252, 108, 0)
    obj_points[30] = (252, 180, 0)
    obj_points[31] = (252, 252, 0)
    obj_points[32] = (288, 0, 0)
    obj_points[33] = (288, 72, 0)
    obj_points[34] = (288, 144, 0)
    obj_points[35] = (288, 216, 0)
    obj_points[36] = (324, 36, 0)
    obj_points[37] = (324, 108, 0)
    obj_points[38] = (324, 180, 0)
    obj_points[39] = (324, 252, 0)
    obj_points[40] = (360, 0, 0)
    obj_points[41] = (360, 72, 0)
    obj_points[42] = (360, 144, 0)
    obj_points[43] = (360, 216, 0)
    return obj_points

def detect_keypoints(image):
    blob_params = cv2.SimpleBlobDetector_Params()
    blob_params.minThreshold = 0
    blob_params.maxThreshold = 255
    blob_detector = cv2.SimpleBlobDetector_create(blob_params)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    keypoints = blob_detector.detect(gray)
    img_with_keypoints = cv2.drawKeypoints(image, keypoints, np.array([]), (0, 255, 0), cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)
    return img_with_keypoints

def find_corners(img_with_keypoints):
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    img_with_keypoints_gray = cv2.cvtColor(img_with_keypoints, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findCirclesGrid(img_with_keypoints, (4, 11), None, flags=cv2.CALIB_CB_ASYMMETRIC_GRID)
    if found:
        refined_corners = cv2.cornerSubPix(img_with_keypoints_gray, corners, (11, 11), (-1, -1), criteria)
        img_with_keypoints = cv2.drawChessboardCorners(img_with_keypoints, (4, 11), refined_corners, found)
        return found, refined_corners, img_with_keypoints
    return found, None, img_with_keypoints

class CameraCalibrator:
    def __init__(self):
        rospy.init_node('calibrate_camera')
        self.calib_folder_path = rospy.get_param('calib_folder')
        self.max_num_images = rospy.get_param('calib_image_num', 100)
        self.intrinsic_pub = rospy.Publisher('/car_1/camera/intrinsic', String, queue_size=10)
        self.image_files = glob.glob(self.calib_folder_path + "/*.png")
        self.bridge = CvBridge()
        self.calibrate_camera()

    def calibrate_camera(self):
        obj_points = create_obj_points()
        obj_point_list = []
        img_point_list = []
        img_idx = 0

        while img_idx < self.max_num_images and img_idx < len(self.image_files):
            image = cv2.imread(self.image_files[img_idx])
            img_with_keypoints = detect_keypoints(image)
            found, corners, img_with_keypoints = find_corners(img_with_keypoints)
            if found:
                obj_point_list.append(obj_points)
                img_point_list.append(corners)
            img_idx += 1

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(obj_point_list, img_point_list, gray.shape[::-1], None, None)
        self.intrinsic_pub.publish(np.array2string(camera_matrix))

if __name__ == "__main__":
    calibrator = CameraCalibrator()
    rospy.spin()