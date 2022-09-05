import logging

from cv_bridge import CvBridge, CvBridgeError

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
