import copy
import threading

import rospy
from sensor_msgs.msg import CompressedImage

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
        self.subscriber = rospy.Subscriber("/kinect_head/rgb/image_color/compressed",
                                           CompressedImage, self.callback, queue_size=1)

        self.color = None
        self.depth = None
        self.lock = threading.Lock()

        print("KinectCameraInterface initialized")

    def callback(self, image_data):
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
