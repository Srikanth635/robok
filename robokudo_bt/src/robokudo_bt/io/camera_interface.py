import copy
import threading

import rospy
import message_filters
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

    def callback(self, image_data, depth_data = None, cam_info = None):
        np_arr = np.fromstring(image_data.data, np.uint8)
        self.lock.acquire()
        self.color = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        self._has_new_data = True
        self.lock.release()

    def set_data(self, cas: robokudo_bt.cas.CAS):
        if not self.has_new_data():
            return

        cas.set(CASViews.TIMESTAMP, 127218)
        self.lock.acquire()
        cas.set(CASViews.COLOR_IMAGE, copy.deepcopy(self.color))
        self._has_new_data = False
        self.lock.release()
