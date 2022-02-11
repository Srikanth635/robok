import copy
import struct
import threading

import rospy
import message_filters
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CompressedImage, CameraInfo

import robokudo_bt.cas
from robokudo_bt.cas import CASViews

import cv2
import numpy as np


class CameraInterface(object):
    def __init__(self):
        self._has_new_data = False

    def has_new_data(self):
        return self._has_new_data

    def set_data(self, cas: robokudo_bt.cas.CAS):
        pass


def depth_convert_workaround(msg):
    # Source: https://answers.ros.org/question/249775/display-compresseddepth-image-python-cv2/

    # 'msg' as type CompressedImage
    depth_fmt, compr_type = msg.format.split(';')
    # remove white space
    depth_fmt = depth_fmt.strip()
    compr_type = compr_type.strip()
    if compr_type != "compressedDepth":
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


class KinectCameraInterface(CameraInterface):
    def __init__(self):
        super(KinectCameraInterface, self).__init__()
        # self.color_subscriber = rospy.Subscriber("/kinect_head/rgb/image_color/compressed",
        #                                          CompressedImage, self.callback, queue_size=1)
        self.color_subscriber = message_filters.Subscriber("/kinect_head/rgb/image_color/compressed", CompressedImage)
        self.depth_subscriber = message_filters.Subscriber("/kinect_head/depth_registered/image_raw/compressedDepth", CompressedImage)
        self.cam_info_subscriber = message_filters.Subscriber("/kinect_head/rgb/camera_info", CameraInfo)

        ts = message_filters.ApproximateTimeSynchronizer([self.color_subscriber, self.depth_subscriber, self.cam_info_subscriber],
                                                         queue_size=10, slop=0.1)
        # ts = message_filters.ApproximateTimeSynchronizer([self.color_subscriber, self.depth_subscriber],
        ts.registerCallback(self.callback)

        self.color = None
        self.depth = None
        self.cam_info = None
        self.lock = threading.Lock()

        print("KinectCameraInterface initialized")

    def callback(self, color_data, depth_data = None, cam_info = None):
        '''
        TODO make this generic. handle the encoding and order properly.
        For standard and compressed images.
        this might also depend on the fix of image_transport_plugins being published as a package.
        Startpoint can be found at the bottom of this method.
        '''

        color_arr = np.fromstring(color_data.data, np.uint8)
        self.lock.acquire()
        self.color = cv2.imdecode(color_arr, cv2.IMREAD_COLOR)
        self.color = self.color[0:960, 0:1280]

        self.depth = depth_convert_workaround(depth_data)

        self.cam_info = cam_info
        self._has_new_data = True
        self.lock.release()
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
        # self.color = cv_rgb_image
        #
        # self._has_new_data = True
        # self.lock.release()

    def set_data(self, cas: robokudo_bt.cas.CAS):
        if not self.has_new_data():
            return

        cas.set(CASViews.TIMESTAMP, 127218)
        self.lock.acquire()
        cas.set(CASViews.COLOR_IMAGE, copy.deepcopy(self.color))
        cas.set(CASViews.DEPTH_IMAGE, copy.deepcopy(self.depth))
        cas.set(CASViews.CAM_INFO, copy.deepcopy(self.cam_info))
        self._has_new_data = False
        self.lock.release()
