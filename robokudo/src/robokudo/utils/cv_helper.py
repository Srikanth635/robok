import logging

import cv2
import numpy
import numpy.typing as npt

from cv_bridge import CvBridge, CvBridgeError

import robokudo.cas
from robokudo import defs

LOGGER = logging.getLogger(defs.PACKAGE_NAME)


def crop_image(image, xy: tuple, wh: tuple):
    # Based on https://stackoverflow.com/a/67799880

    (x, y) = xy
    (w, h) = wh
    crop = image[y:y + h, x:x + w]
    return crop


def convert_ros_to_cv_image(ros_image):
    """Convert a ros image to a CV image."""
    cv_rgb_image = None
    bridge = CvBridge()
    try:
        cv_rgb_image = bridge.imgmsg_to_cv2(ros_image)
    except CvBridgeError as e:
        LOGGER.error(e)
        raise e
    return cv_rgb_image


def convert_cv_to_ros_image(cv_image):
    """Convert a CV image to a ROS image."""
    bridge = CvBridge()
    ros_rgb_image = None
    try:
        ros_rgb_image = bridge.cv2_to_imgmsg(cv_image, encoding="passthrough")
    except CvBridgeError as e:
        LOGGER.error(e)
        raise e
    return ros_rgb_image


def get_scaled_color_image_for_depth_image(cas: robokudo.cas.CAS, color_image: npt.NDArray) -> npt.NDArray:
    """
    If the color2depth ratio is not 1,1, we will usually scale the color image to the same size
    the depth image has. This method will get check if a conversion is required and will return the
    correct size. This is usually called before o3d.geometry.RGBDImage.create_from_color_and_depth is called,
    so that depth and color image match.

    :param cas: The robokudo.cas.CAS where the COLOR2DEPTH_RATIO is stored.
    :param color_image: The color image to be adjusted
    :return: A resized copy of the color image if a resize necessary. Otherwise, the unchanged color_image
    is returned.
    """
    color2depth_ratio = cas.get(robokudo.cas.CASViews.COLOR2DEPTH_RATIO)

    if not color2depth_ratio:
        raise RuntimeError("No Color to Depth Ratio set. Can't continue.")

    if color2depth_ratio == (1, 1):
        resized_color = color_image
    else:
        c2d_ratio_x = color2depth_ratio[0]
        c2d_ratio_y = color2depth_ratio[1]
        resized_color = cv2.resize(color_image, None,
                                   fx=c2d_ratio_x,
                                   fy=c2d_ratio_y, interpolation=cv2.INTER_NEAREST)

    return resized_color


def get_hsv_for_rgb_color(rgb: tuple) -> npt.NDArray:
    return cv2.cvtColor(numpy.uint8([[list(rgb)]]), cv2.COLOR_RGB2HSV_FULL)


def get_hsv_for_bgr_color(bgr: tuple) -> npt.NDArray:
    return cv2.cvtColor(numpy.uint8([[list(bgr)]]), cv2.COLOR_BGR2HSV_FULL)
