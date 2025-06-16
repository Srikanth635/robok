"""
Camera interface module for RoboKudo.

This module provides base classes and implementations for interfacing with
various camera types in RoboKudo. It supports:

* ROS camera interfaces (raw and compressed)
* Kinect-style RGB-D cameras
* Camera calibration handling
* Transform lookups
* Synchronized data acquisition
* Thread-safe operation

The module handles:

* RGB and depth image acquisition
* Camera calibration information
* Camera-to-world transforms
* Data synchronization
* Format conversions
"""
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


class CameraInterface(object):
    """
    Base class for all camera interfaces in RoboKudo.

    This class defines the basic interface that all camera implementations
    must provide. It handles configuration and data availability tracking.

    :ivar _has_new_data: Whether new data is available
    :type _has_new_data: bool
    :ivar camera_config: Camera configuration object
    :type camera_config: Any
    :ivar rk_logger: RoboKudo logger instance
    :type rk_logger: logging.Logger
    """

    def __init__(self, camera_config):
        """
        Initialize the camera interface.

        :param camera_config: Configuration for the camera
        :type camera_config: Any
        """
        self._has_new_data = False
        self.camera_config = camera_config
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

    def has_new_data(self):
        """
        Check if new data is available.

        :return: True if new data is available, False otherwise
        :rtype: bool
        """
        return self._has_new_data

    def set_data(self, cas: robokudo.cas.CAS):
        """
        Update the Common Analysis Structure with camera data.

        This method should be implemented by subclasses to read, convert,
        and store camera data in the CAS. For interfaces using callbacks,
        the main conversion work should be done here to keep callbacks light.

        :param cas: Common Analysis Structure to update
        :type cas: robokudo.cas.CAS
        :raises NotImplementedError: Must be implemented by subclasses
        """
        raise NotImplementedError


class ROSCameraInterface(CameraInterface):
    """
    Base class for ROS-based camera interfaces.

    This class extends the base camera interface with ROS-specific
    functionality like transform lookups and camera intrinsics handling.

    :ivar lookup_viewpoint: Whether to look up camera transforms
    :type lookup_viewpoint: bool
    :ivar tf_from: Transform source frame
    :type tf_from: str
    :ivar tf_to: Transform target frame
    :type tf_to: str
    :ivar transform_listener: ROS transform listener
    :type transform_listener: tf.TransformListener
    """

    def __init__(self, camera_config):
        """
        Initialize the ROS camera interface.

        :param camera_config: Configuration for the ROS camera
        :type camera_config: Any
        """
        super().__init__(camera_config)

        if hasattr(self.camera_config, "lookup_viewpoint"):
            self.lookup_viewpoint = self.camera_config.lookup_viewpoint
            self.tf_from = camera_config.tf_from
            self.tf_to = camera_config.tf_to
        else:
            self.lookup_viewpoint = False

        if self.lookup_viewpoint:
            self.transform_listener = robokudo.io.tf_listener_proxy.instance()

    def lookup_transform(self):
        """
        Look up the camera transform from TF.

        :return: True if transform lookup succeeded, False otherwise
        :rtype: bool
        """
        if self.lookup_viewpoint:
            # print('CIK: Looking up viewpoint')
            try:
                # print('CIK: Before wait')
                self.transform_listener.waitForTransform(self.tf_to, self.tf_from, self.timestamp, rospy.Duration(2.0))
                # print('CIK: After wait')
                self.cam_translation, self.cam_quaternion = \
                    self.transform_listener.lookupTransform(self.tf_to, self.tf_from, self.timestamp)
            except Exception as err:
                print(f"Camera Interface lookup_transform: Exception caught: {err}")
                return False

        # TODO Migrate the 'onlyStableViewpoints' option to compare the delta between the last and current transform
        return True

    def set_o3d_cam_intrinsics_from_ros_cam_info(self):
        """
        Convert ROS camera info to Open3D camera intrinsics.

        Creates an Open3D camera intrinsics object from the ROS camera
        calibration parameters.
        """
        # TODO Use o3d_helper.o3d_cam_intrinsics_from_ros_cam_info(cam_info):
        # Construct o3d camera intrinsics from cam info in CAS
        self.cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()
        width = self.cam_info.width
        height = self.cam_info.height
        fx = self.cam_info.K[0]
        cx = self.cam_info.K[2]
        fy = self.cam_info.K[4]
        cy = self.cam_info.K[5]
        self.cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)


def depth_convert_workaround(msg):
    """
    Convert compressed depth image to proper depth format.

    This is a workaround for handling compressed depth images in ROS.
    Source: https://answers.ros.org/question/249775/display-compresseddepth-image-python-cv2/

    :param msg: Compressed depth image message
    :type msg: sensor_msgs.msg.CompressedImage
    :return: Depth image as numpy array
    :rtype: numpy.ndarray
    :raises Exception: If compression type is wrong or decoding fails
    """
    # 'msg' as type CompressedImage
    depth_fmt, compr_type = msg.format.split(';')
    # remove white space
    depth_fmt = depth_fmt.strip()
    compr_type = compr_type.strip()
    if "compressedDepth" not in compr_type:  # we use 'not in' here, because the astra camera returns
        # 'compressedDepth.png' while other drivers might just return 'compressedDepth'
        raise Exception("Compression type is not 'compressedDepth'."
                        "You probably subscribed to the wrong topic.")

    # remove header from raw data
    depth_header_size = 12
    raw_data = msg.data[depth_header_size:]

    depth_img_raw = cv2.imdecode(np.fromstring(raw_data, np.uint8), cv2.IMREAD_UNCHANGED)
    if depth_img_raw is None:
        # probably wrong header size
        raise Exception("Could not decode compressed depth image."
                        "You may need to change 'depth_header_size'!")

    if depth_fmt == "16UC1":
        # write raw image data
        return depth_img_raw
    elif depth_fmt == "32FC1":
        raw_header = msg.data[:depth_header_size]
        # header: int, float, float
        [compfmt, depthQuantA, depthQuantB] = struct.unpack('iff', raw_header)
        depth_img_scaled = depthQuantA / (depth_img_raw.astype(np.float32) - depthQuantB)
        # filter max values
        depth_img_scaled[depth_img_raw == 0] = 0

        # depth_img_scaled provides distance in meters as f32
        # for storing it as png, we need to convert it to 16UC1 again (depth in mm)
        depth_img_mm = (depth_img_scaled * 1000).astype(np.uint16)
        return depth_img_mm
    else:
        raise Exception("Decoding of '" + depth_fmt + "' is not implemented!")


class KinectCameraInterface(ROSCameraInterface):
    """
    Interface for Kinect-style RGB-D cameras using ROS.

    This class implements a camera interface for RGB-D cameras that publish
    color and depth images through ROS topics. It supports both raw and
    compressed image formats.

    :ivar color_subscriber: Color image subscriber
    :type color_subscriber: message_filters.Subscriber
    :ivar depth_subscriber: Depth image subscriber
    :type depth_subscriber: message_filters.Subscriber
    :ivar cam_info_subscriber: Camera info subscriber
    :type cam_info_subscriber: message_filters.Subscriber
    :ivar color: Latest color image
    :type color: numpy.ndarray
    :ivar depth: Latest depth image
    :type depth: numpy.ndarray
    :ivar cam_info: Latest camera calibration
    :type cam_info: sensor_msgs.msg.CameraInfo
    :ivar cam_intrinsic: Open3D camera intrinsics
    :type cam_intrinsic: o3d.camera.PinholeCameraIntrinsic
    :ivar color2depth_ratio: Ratio between color and depth image sizes
    :type color2depth_ratio: tuple
    :ivar cam_translation: Camera translation from TF
    :type cam_translation: list
    :ivar cam_quaternion: Camera rotation from TF
    :type cam_quaternion: list
    :ivar timestamp: Latest message timestamp
    :type timestamp: rospy.Time
    :ivar lock: Thread synchronization lock
    :type lock: threading.Lock
    """

    def __init__(self, camera_config):
        """
        Initialize the Kinect camera interface.

        Sets up ROS subscribers and synchronization for color, depth,
        and camera info topics.

        :param camera_config: Configuration for the Kinect camera
        :type camera_config: Any
        """
        super().__init__(camera_config)

        # TODO Handle type hints like 'compressed', 'compressedDepth' and 'raw'
        if self.compressed_color_configured():
            self.color_subscriber = message_filters.Subscriber(camera_config.topic_color, CompressedImage)
        else:
            self.color_subscriber = message_filters.Subscriber(camera_config.topic_color, Image)

        if self.compressed_depth_configured():
            self.depth_subscriber = message_filters.Subscriber(camera_config.topic_depth, CompressedImage)
        else:
            self.depth_subscriber = message_filters.Subscriber(camera_config.topic_depth, Image)
        self.cam_info_subscriber = message_filters.Subscriber(camera_config.topic_cam_info, CameraInfo)

        ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_subscriber, self.depth_subscriber, self.cam_info_subscriber],
            queue_size=10, slop=0.4)
        # ts = message_filters.ApproximateTimeSynchronizer([self.color_subscriber, self.depth_subscriber],
        ts.registerCallback(self.callback)

        self.rk_logger.info("Subscribed to: ")
        self.rk_logger.info(f"  {camera_config.topic_color}")
        self.rk_logger.info(f"  {camera_config.topic_depth}")
        self.rk_logger.info(f"  {camera_config.topic_cam_info}")

        self.color = None
        # self.color_timestamp = None
        self.depth = None
        self.cam_info = None
        self.cam_intrinsic = None
        self.color2depth_ratio = None
        self.cam_translation = None
        self.cam_quaternion = None
        self.timestamp = None
        self.lock = threading.Lock()

        print("KinectCameraInterface initialized")

    def compressed_depth_configured(self):
        """
        Check if compressed depth images are configured.

        :return: True if compressed depth is configured, False otherwise
        :rtype: bool
        """
        return hasattr(self.camera_config, "depth_hints") and self.camera_config.depth_hints == "compressedDepth"

    def compressed_color_configured(self):
        """
        Check if compressed color images are configured.

        :return: True if compressed color is configured, False otherwise
        :rtype: bool
        """
        return hasattr(self.camera_config, "color_hints") and self.camera_config.color_hints == "compressed"


    """
    TODO make this generic. handle the encoding and order properly.
    For standard and compressed images.
    this might also depend on the fix of image_transport_plugins being published as a package.
    Startpoint can be found at the bottom of this method.
    """
    def callback(self, color_data, depth_data=None, cam_info=None):
        """
        Process synchronized camera data.

        This callback handles incoming color, depth, and camera info messages.
        It converts the data to OpenCV format and stores it for later use.

        :param color_data: Color image message
        :type color_data: sensor_msgs.msg.Image or sensor_msgs.msg.CompressedImage
        :param depth_data: Depth image message
        :type depth_data: sensor_msgs.msg.Image or sensor_msgs.msg.CompressedImage
        :param cam_info: Camera calibration message
        :type cam_info: sensor_msgs.msg.CameraInfo
        """
        self.lock.acquire()

        if self.compressed_color_configured():
            color_arr = np.fromstring(color_data.data, np.uint8)
            self.color = cv2.imdecode(color_arr, cv2.IMREAD_COLOR)
        else:
            bridge = CvBridge()
            self.color = bridge.imgmsg_to_cv2(color_data)
            # This line was introduced for the uncompressed orbbec handling
            # TODO Check if other ros cams behave the same way (flipped colors)
            self.color = cv2.cvtColor(self.color, cv2.COLOR_RGB2BGR)

        self.timestamp = color_data.header.stamp

        if self.compressed_depth_configured():
            # Conversion workaround for compressed depth images.
            self.depth = depth_convert_workaround(depth_data)
        else:
            bridge = CvBridge()
            self.depth = bridge.imgmsg_to_cv2(depth_data)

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

        # cas.set(CASViews.TIMESTAMP, self.color_timestamp)
        self.lock.acquire()

        if self.camera_config.hi_res_mode:
            self.color = self.color[0:960, 0:1280]  # make it match the 4:3 ratio of the depth image

        # Construct o3d camera intrinsics from cam info in CAS
        self.cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()
        width = self.cam_info.width
        height = self.cam_info.height
        if self.camera_config.hi_res_mode:
            height = 960  # we assume that the kinect right now only outputs 1280x960 images with the 4:3 crop that
            # has been applied above earlier

        fx = self.cam_info.K[0]
        cx = self.cam_info.K[2]
        fy = self.cam_info.K[4]
        cy = self.cam_info.K[5]
        self.cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)

        self.color2depth_ratio = self.camera_config.color2depth_ratio
        # Please note that distortion parameters are not implemented in O3D as of today.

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
        self.lock.release()

# Archived ROS lookup
# '16UC1; compressedDepth'
# bridge = CvBridge()
# self.lock.acquire()
# try:
#     cv_rgb_image = bridge.imgmsg_to_cv2(image_data)
#     cv_depth_image = bridge.imgmsg_to_cv2(depth_data)
# except CvBridgeError as e:
#     print(e)
#     self.lock.release()
#     return
#
# (rows, cols, channels) = cv_rgb_image.shape
# print(f'RGB image parameters (rows,cols,channels,pixels,type): {rows}, {cols}, {channels}, {cv_rgb_image.size}, {cv_rgb_image.dtype}')
# (rows, cols) = cv_depth_image.shape
# print(f'Depth image parameters (rows,cols,pixels,type): {rows}, {cols}, {cv_depth_image.size}, {cv_depth_image.dtype}')
#
