import copy
import logging
import struct
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.time import Time
from rclpy.clock import Clock
from rclpy.duration import Duration
from sensor_msgs.msg import CompressedImage, CameraInfo, Image
import open3d as o3d

import robokudo.cas
from robokudo.cas import CASViews

import cv2
import numpy as np

import robokudo.io.tf_listener_proxy
import robokudo.types.tf

class CameraInterface:
    def __init__(self, camera_config):
        self._has_new_data = False
        self.camera_config = camera_config
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

    def has_new_data(self):
        return self._has_new_data

    def set_data(self, cas: robokudo.cas.CAS):
        raise NotImplementedError


class ROSCameraInterface(CameraInterface):
    def __init__(self, camera_config):
        super().__init__(camera_config)

        self.lookup_viewpoint = hasattr(self.camera_config, "lookup_viewpoint") and self.camera_config.lookup_viewpoint
        if self.lookup_viewpoint:
            self.tf_from = camera_config.tf_from
            self.tf_to = camera_config.tf_to
            self.transform_listener = robokudo.io.tf_listener_proxy.instance()

    def lookup_transform(self):
        if self.lookup_viewpoint:
            try:
                self.transform_listener.wait_for_transform(self.tf_to, self.tf_from, self.timestamp, Duration(seconds=2.0))
                self.cam_translation, self.cam_quaternion = \
                    self.transform_listener.lookup_transform(self.tf_to, self.tf_from, self.timestamp)
            except Exception as err:
                print(f"Camera Interface lookup_transform: Exception caught: {err}")
                return False

        return True

    def set_o3d_cam_intrinsics_from_ros_cam_info(self):
        self.cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()
        width = self.cam_info.width
        height = self.cam_info.height
        fx = self.cam_info.K[0]
        cx = self.cam_info.K[2]
        fy = self.cam_info.K[4]
        cy = self.cam_info.K[5]
        self.cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)


def depth_convert_workaround(msg):
    depth_fmt, compr_type = msg.format.split(';')
    depth_fmt = depth_fmt.strip()
    compr_type = compr_type.strip()
    if "compressedDepth" not in compr_type:
        raise Exception("Compression type is not 'compressedDepth'.")

    depth_header_size = 12
    raw_data = msg.data[depth_header_size:]

    depth_img_raw = cv2.imdecode(np.frombuffer(raw_data, np.uint8), cv2.IMREAD_UNCHANGED)
    if depth_img_raw is None:
        raise Exception("Could not decode compressed depth image.")

    if depth_fmt == "16UC1":
        return depth_img_raw
    elif depth_fmt == "32FC1":
        raw_header = msg.data[:depth_header_size]
        [compfmt, depthQuantA, depthQuantB] = struct.unpack('iff', raw_header)
        depth_img_scaled = depthQuantA / (depth_img_raw.astype(np.float32) - depthQuantB)
        depth_img_scaled[depth_img_raw == 0] = 0

        depth_img_mm = (depth_img_scaled * 1000).astype(np.uint16)
        return depth_img_mm
    else:
        raise Exception("Decoding of '" + depth_fmt + "' is not implemented!")


class KinectCameraInterface(ROSCameraInterface):
    def __init__(self, camera_config):
        super().__init__(camera_config)
        qos_profile = QoSProfile(depth=10)
        self.node = None
        self.color_subscriber = None
        self.depth_subscriber = None
        self.cam_info_subscriber = None

        self.color = None
        self.depth = None
        self.cam_info = None
        self.cam_intrinsic = None
        self.color2depth_ratio = None
        self.cam_translation = None
        self.cam_quaternion = None
        self.timestamp = None
        self.lock = threading.Lock()

        print("KinectCameraInterface initialized")

    def initialize_node(self):
        self.node = Node('kinect_camera_interface')
        qos_profile = QoSProfile(depth=10)
        self.color_subscriber = self.node.create_subscription(
            CompressedImage if self.compressed_color_configured() else Image,
            self.camera_config.topic_color,
            self.color_callback,
            qos_profile
        )
        self.depth_subscriber = self.node.create_subscription(
            CompressedImage if self.compressed_depth_configured() else Image,
            self.camera_config.topic_depth,
            self.depth_callback,
            qos_profile
        )
        self.cam_info_subscriber = self.node.create_subscription(
            CameraInfo,
            self.camera_config.topic_cam_info,
            self.cam_info_callback,
            qos_profile
        )

        self.rk_logger.info("Subscribed to: ")
        self.rk_logger.info(f"  {self.camera_config.topic_color}")
        self.rk_logger.info(f"  {self.camera_config.topic_depth}")
        self.rk_logger.info(f"  {self.camera_config.topic_cam_info}")

    def compressed_color_configured(self):
        return hasattr(self.camera_config, "color_hints") and self.camera_config.color_hints == "compressed"

    def compressed_depth_configured(self):
        return hasattr(self.camera_config, "depth_hints") and self.camera_config.depth_hints == "compressedDepth"

    def color_callback(self, msg):
        with self.lock:
            if self.compressed_color_configured():
                color_arr = np.frombuffer(msg.data, np.uint8)
                self.color = cv2.imdecode(color_arr, cv2.IMREAD_COLOR)
            else:
                bridge = CvBridge()
                self.color = bridge.imgmsg_to_cv2(msg)
                self.color = cv2.cvtColor(self.color, cv2.COLOR_RGB2BGR)
            self.timestamp = msg.header.stamp

    def depth_callback(self, msg):
        with self.lock:
            if self.compressed_depth_configured():
                self.depth = depth_convert_workaround(msg)
            else:
                bridge = CvBridge()
                self.depth = bridge.imgmsg_to_cv2(msg)

    def cam_info_callback(self, msg):
        with self.lock:
            self.cam_info = msg
            if self.lookup_transform():
                self._has_new_data = True

    def set_data(self, cas: robokudo.cas.CAS):
        if not self.has_new_data():
            return

        with self.lock:
            if self.camera_config.hi_res_mode:
                self.color = self.color[0:960, 0:1280]

            self.set_o3d_cam_intrinsics_from_ros_cam_info()
            self.color2depth_ratio = self.camera_config.color2depth_ratio

            cas.set(CASViews.COLOR_IMAGE, self.color)
            cas.set(CASViews.DEPTH_IMAGE, self.depth)
            cas.set(CASViews.CAM_INFO, self.cam_info)
            cas.set(CASViews.CAM_INTRINSIC, self.cam_intrinsic)
            cas.set(CASViews.COLOR2DEPTH_RATIO, self.color2depth_ratio)

            if self.lookup_viewpoint:
                st = robokudo.types.tf.StampedTransform()
                st.rotation = self.cam_quaternion
                st.translation = self.cam_translation
                st.frame = self.tf_from
                st.child_frame = self.tf_to
                st.timestamp = self.timestamp
                cas.set(CASViews.VIEWPOINT_CAM_TO_WORLD, st)

            self._has_new_data = False


def main(args=None):
    rclpy.init(args=args)

    kinect_camera_config = robokudo.descriptors.camera_configs.config_kinect_robot_wo_transform.CameraConfig()
    camera_interface = KinectCameraInterface(kinect_camera_config)
    camera_interface.initialize_node()

    rclpy.spin(camera_interface.node)  # Keep the node running

    camera_interface.node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

