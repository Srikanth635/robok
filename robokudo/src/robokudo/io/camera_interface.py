import copy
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
    def __init__(self, camera_config):
        self._has_new_data = False
        self.camera_config = camera_config

    def has_new_data(self):
        return self._has_new_data

    def set_data(self, cas: robokudo.cas.CAS):
        """
        This method is supposed to read in, convert (if needed) and put the data into the CAS.
        If you are running a CameraInterface which is getting data via callback methods, please make sure
        to keep callbacks light and do the main conversion work here!
        Callbacks should be short.

        :param cas: The CAS where the data should be placed in
        """
        raise NotImplementedError


class ROSCameraInterface(CameraInterface):
    def __init__(self, camera_config):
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
    # Source: https://answers.ros.org/question/249775/display-compresseddepth-image-python-cv2/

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

    def __init__(self, camera_config):
        super().__init__(camera_config)

        # TODO Handle type hints like 'compressed', 'compressedDepth' and 'raw'
        self.color_subscriber = message_filters.Subscriber(camera_config.topic_color, CompressedImage)
        self.depth_subscriber = message_filters.Subscriber(camera_config.topic_depth, CompressedImage)
        self.cam_info_subscriber = message_filters.Subscriber(camera_config.topic_cam_info, CameraInfo)

        ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_subscriber, self.depth_subscriber, self.cam_info_subscriber],
            queue_size=10, slop=0.1)
        # ts = message_filters.ApproximateTimeSynchronizer([self.color_subscriber, self.depth_subscriber],
        ts.registerCallback(self.callback)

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

    def callback(self, color_data, depth_data=None, cam_info=None):
        '''
        TODO make this generic. handle the encoding and order properly.
        For standard and compressed images.
        this might also depend on the fix of image_transport_plugins being published as a package.
        Startpoint can be found at the bottom of this method.
        '''

        color_arr = np.fromstring(color_data.data, np.uint8)
        self.lock.acquire()
        self.color = cv2.imdecode(color_arr, cv2.IMREAD_COLOR)
        self.timestamp = color_data.header.stamp
        # Conversion workaround for compressed depth images.
        self.depth = depth_convert_workaround(depth_data)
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


class UnrealVisionBridgeInterface(ROSCameraInterface):
    """
    A camera interface that can talk to https://github.com/code-iai/unreal_vision_bridge
    to get RGBD data from unreal. Make sure to have the bridge running beforehand to get data.
    """

    def __init__(self, camera_config):
        super().__init__(camera_config)

        # TODO Add object mask information
        self.color_subscriber = message_filters.Subscriber("/unreal_vision/image_color", Image)
        self.depth_subscriber = message_filters.Subscriber("/unreal_vision/image_depth", Image)
        self.cam_info_subscriber = message_filters.Subscriber("/unreal_vision/camera_info", CameraInfo)

        ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_subscriber, self.depth_subscriber, self.cam_info_subscriber],
            queue_size=10, slop=0.1)
        ts.registerCallback(self.callback)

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

        print("UnrealVisionBridgeInterface initialized")

    def callback(self, color_data, depth_data=None, cam_info=None):
        """
        TODO make this generic. handle the encoding and order properly.
        For standard and compressed images.
        this might also depend on the fix of image_transport_plugins being published as a package.
        Startpoint can be found at the bottom of this method.
        """

        self.lock.acquire()
        self.timestamp = color_data.header.stamp

        bridge = CvBridge()
        try:
            cv_rgb_image = bridge.imgmsg_to_cv2(color_data)
            cv_depth_image = bridge.imgmsg_to_cv2(depth_data)
        except Exception as e:
            print(f"UnrealVisionBridgeInterface ERROR. Exception caught: {e}")
            self.lock.release()
            return

        self.color = cv_rgb_image

        # the next one is weird - You will get a float32 typed numpy array,
        # but o3d.geometry.Image (in ImagePreprocessor) complains if you don't explicitly type it here like this:
        # self.depth = cv_depth_image.astype(np.float32)
        # But it also works when we do the necessary scaling?
        self.depth = cv_depth_image * 1000

        self.cam_info = cam_info

        self.set_o3d_cam_intrinsics_from_ros_cam_info()
        self.color2depth_ratio = (1, 1)
        # Please note that distortion parameters are not implemented in O3D as of today.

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
