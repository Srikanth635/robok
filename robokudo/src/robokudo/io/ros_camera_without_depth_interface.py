import copy
import logging
import struct
import threading

import rospy
import message_filters
import tf
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CompressedImage, CameraInfo, Image
import open3d as o3d

import robokudo.cas
from robokudo.cas import CASViews

import cv2
import numpy as np

import robokudo.io.tf_listener_proxy
import robokudo.types.tf

import robokudo.io.tf_listener_proxy
import robokudo.types.tf

from cv_bridge import CvBridge

from robokudo.io.camera_interface import ROSCameraInterface


class ROSCameraWithoutDepthInterface(ROSCameraInterface):

    def __init__(self, camera_config):
        super().__init__(camera_config)

        # TODO Handle type hints like 'compressed', 'compressedDepth' and 'raw'
        self.color_subscriber = message_filters.Subscriber(camera_config.topic_color, Image)

        self.cam_info_subscriber = message_filters.Subscriber(camera_config.topic_cam_info, CameraInfo)

        ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_subscriber, self.cam_info_subscriber],
            queue_size=10, slop=0.4)
        ts.registerCallback(self.callback)

        self.rk_logger.info("Subscribed to: ")
        self.rk_logger.info(f"  {camera_config.topic_color}")
        self.rk_logger.info(f"  {camera_config.topic_cam_info}")

        self.color = None
        self.cam_info = None
        self.cam_intrinsic = None
        self.color2depth_ratio = None
        self.cam_translation = None
        self.cam_quaternion = None
        self.timestamp = None
        self.lock = threading.Lock()

        # hack because my rosbag has image topic
        self.bridge = CvBridge()

        print("ROSCameraWithoutDepthInterface initialized")

    def rotate_camera_intrinsics(self, K, image_size, rotation='90_ccw'):
        """
        Adjusts camera intrinsics for a 90 degree rotation.

        Parameters:
        - K: (3x3 ndarray) original camera intrinsic matrix
        - image_size: (width, height) tuple of original image size
        - rotation: '90_ccw', '90_cw', '180' (default is 90° counter-clockwise)

        Returns:
        - K_new: (3x3 ndarray) adjusted camera intrinsic matrix
        - new_image_size: (width, height) after rotation
        """
        width, height = image_size
        f_x = K[0, 0]
        f_y = K[1, 1]
        c_x = K[0, 2]
        c_y = K[1, 2]

        if rotation == '90_ccw':
            new_K = np.array([
                [f_y, 0, c_y],
                [0, f_x, width - c_x],
                [0, 0, 1]
            ])
            new_size = (height, width)

        elif rotation == '90_cw':
            new_K = np.array([
                [f_y, 0, height - c_y],
                [0, f_x, c_x],
                [0, 0, 1]
            ])
            new_size = (height, width)

        elif rotation == '180':
            new_K = np.array([
                [f_x, 0, width - c_x],
                [0, f_y, height - c_y],
                [0, 0, 1]
            ])
            new_size = (width, height)

        else:
            raise ValueError("Unsupported rotation type. Use '90_ccw', '90_cw', or '180'.")

        return new_K, new_size

    def rotate_image_and_intrinsics(self, img, K, rotation='90_ccw'):
        h, w = img.shape[:2]
        if rotation == '90_ccw':
            img_rotated = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
        elif rotation == '90_cw':
            img_rotated = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
        elif rotation == '180':
            img_rotated = cv2.rotate(img, cv2.ROTATE_180)
        else:
            raise ValueError("Unsupported rotation type.")

        K_new, new_size = self.rotate_camera_intrinsics(K, (w, h), rotation)
        return img_rotated, K_new, new_size

    def callback(self, color_data, cam_info=None):
        '''
        TODO make this generic. handle the encoding and order properly.
        For standard and compressed images.
        this might also depend on the fix of image_transport_plugins being published as a package.
        Startpoint can be found at the bottom of this method.
        '''

        # hack becasue my rosbag has image topics
        # color_arr = np.fromstring(color_data.data, np.uint8)
        self.lock.acquire()
        # self.color = cv2.imdecode(color_arr, cv2.IMREAD_COLOR)
        self.color = self.bridge.imgmsg_to_cv2(color_data, desired_encoding='bgr8')
        self.timestamp = color_data.header.stamp

        self.cam_info = cam_info

        if not self.lookup_transform():
            self._has_new_data = False
            self.lock.release()
            return

        self._has_new_data = True
        self.lock.release()

    def set_data(self, cas: robokudo.cas.CAS):
        if not self.has_new_data():
            return

        self.lock.acquire()

        # Construct o3d camera intrinsics from cam info in CAS
        self.cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()
        width = self.cam_info.width
        height = self.cam_info.height

        fx = self.cam_info.K[0]
        cx = self.cam_info.K[2]
        fy = self.cam_info.K[4]
        cy = self.cam_info.K[5]
        if self.camera_config.rotate_image is None:
            self.cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)
        else:
            # Rotate the image as desired AND fix camera parameters.
            K = np.array([
                [fx, 0, cx],
                [0, fy, cy],
                [0, 0, 1]
            ])
            # 1) calculate cam intrinsics
            # 2) modify ROS cam info setting
            rotated_img, K_rotated, new_size = \
                self.rotate_image_and_intrinsics(self.color, K=K, rotation=self.camera_config.rotate_image)
            self.color = rotated_img
            k_flat = K_rotated.flatten()
            fx = k_flat[0]
            cx = k_flat[2]
            fy = k_flat[4]
            cy = k_flat[5]
            width, height = new_size
            # K is an immutable Tuple, so we have to override it completely
            self.cam_info.K = (fx, 0, cx, 0, fy, cy, 0, 0, 1)
            self.cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)

        cas.set(CASViews.COLOR_IMAGE, self.color)
        cas.set(CASViews.DEPTH_IMAGE, None)
        cas.set(CASViews.CAM_INFO, self.cam_info)
        cas.set(CASViews.CAM_INTRINSIC, self.cam_intrinsic)
        cas.set(CASViews.COLOR2DEPTH_RATIO, (1, 1))

        if self.lookup_viewpoint:
            st = robokudo.types.tf.StampedTransform()
            st.rotation = self.cam_quaternion
            st.translation = self.cam_translation
            st.frame = self.tf_from
            st.child_frame = self.tf_to
            st.timestamp = self.timestamp
            cas.set(CASViews.VIEWPOINT_CAM_TO_WORLD, st)

        self._has_new_data = False
        self.lock.release()
