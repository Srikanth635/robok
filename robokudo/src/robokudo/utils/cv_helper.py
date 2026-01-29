"""OpenCV helper utilities for Robokudo.

This module provides helper functions for working with OpenCV images and operations.
It supports:

* Image cropping and ROI handling
* ROS-OpenCV image conversion
* Color space conversions
* Bounding box operations
* Image scaling and resizing
* Drawing utilities

The module integrates with:
* OpenCV for image processing
* ROS for image message handling
* NumPy for numerical operations
* CAS for data management
"""

import logging

import cv2
import numpy
import numpy.typing as npt
from cv_bridge import CvBridge, CvBridgeError

import robokudo.cas
import robokudo.types.cv
from robokudo import defs

LOGGER = logging.getLogger(defs.PACKAGE_NAME)


def crop_image(image: npt.NDArray, xy: tuple, wh: tuple) -> npt.NDArray:
    """Crop region from image using coordinates and dimensions.

    Based on https://stackoverflow.com/a/67799880

    :param image: Input image
    :type image: npt.NDArray
    :param xy: Top-left corner coordinates (x,y)
    :type xy: tuple
    :param wh: Width and height of crop region (w,h)
    :type wh: tuple
    :return: Cropped image region
    :rtype: npt.NDArray
    """
    (x, y) = xy
    (w, h) = wh

    x0, y0 = max(xy[0], 0), max(xy[1], 0)
    x1, y1 = min(x + w, image.shape[1]), min(y + h, image.shape[0])

    crop = image[y0:y1, x0:x1]
    return crop


def crop_image_roi(image: npt.NDArray, roi: robokudo.types.cv.ImageROI) -> npt.NDArray:
    """Crop region from image using ROI object.

    :param image: Input image
    :type image: npt.NDArray
    :param roi: Region of interest
    :type roi: robokudo.types.cv.ImageROI
    :return: Cropped image region
    :rtype: npt.NDArray
    """
    return crop_image(image,
                      (roi.roi.pos.x, roi.roi.pos.y),
                      (roi.roi.width, roi.roi.height))


def convert_ros_to_cv_image(ros_image) -> npt.NDArray:
    """Convert ROS image message to OpenCV image.

    :param ros_image: ROS image message
    :type ros_image: sensor_msgs.Image
    :return: OpenCV image array
    :rtype: npt.NDArray
    :raises CvBridgeError: If conversion fails
    """
    cv_rgb_image = None
    bridge = CvBridge()
    try:
        cv_rgb_image = bridge.imgmsg_to_cv2(ros_image)
    except CvBridgeError as e:
        LOGGER.error(e)
        raise e
    return cv_rgb_image


def convert_cv_to_ros_image(cv_image):
    """Convert OpenCV image to ROS image message.

    :param cv_image: OpenCV image array
    :type cv_image: npt.NDArray
    :return: ROS image message
    :rtype: sensor_msgs.Image
    :raises CvBridgeError: If conversion fails
    """
    bridge = CvBridge()
    ros_rgb_image = None
    try:
        ros_rgb_image = bridge.cv2_to_imgmsg(cv_image, encoding="passthrough")
    except CvBridgeError as e:
        LOGGER.error(e)
        raise e
    return ros_rgb_image


def get_scaled_color_image_for_depth_image(cas: robokudo.cas.CAS, color_image: npt.NDArray) -> npt.NDArray:
    """Scale color image to match depth image resolution.

    If the color2depth ratio is not 1,1, we will usually scale the color image to the same size
    the depth image has. This method will get check if a conversion is required and will return the
    correct size. This is usually called before o3d.geometry.RGBDImage.create_from_color_and_depth is called,
    so that depth and color image match.

    :param cas: The robokudo.cas.CAS where the COLOR2DEPTH_RATIO is stored.
    :type cas: robokudo.cas.CAS
    :param color_image: The color image to be adjusted
    :type color_image: npt.NDArray
    :return: A resized copy of the color image if a resize necessary. Otherwise, the unchanged color_image
    is returned.
    :rtype: npt.NDArray
    :raises RuntimeError: If color-to-depth ratio not set in CAS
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


def get_scale_coordinates(color2depth_ratio: tuple, coordinates: tuple) -> tuple:
    """Scale coordinates based on color-to-depth ratio.

    :param color2depth_ratio: Scale factors (x_scale, y_scale)
    :type color2depth_ratio: tuple
    :param coordinates: Input coordinates (x, y)
    :type coordinates: tuple
    :return: Scaled coordinates
    :rtype: tuple
    :raises RuntimeError: If color-to-depth ratio not provided
    """
    if not color2depth_ratio:
        raise RuntimeError("No Color to Depth Ratio set. Can't continue.")

    if color2depth_ratio == (1, 1):
        return coordinates

    return (color2depth_ratio[0] * coordinates[0],
            color2depth_ratio[1] * coordinates[1])


def get_hsv_for_rgb_color(rgb: tuple) -> npt.NDArray:
    """Convert RGB color to HSV color space.

    :param rgb: RGB color values (r,g,b)
    :type rgb: tuple
    :return: HSV color values
    :rtype: npt.NDArray
    """
    return cv2.cvtColor(numpy.uint8([[list(rgb)]]), cv2.COLOR_RGB2HSV_FULL)


def get_hsv_for_bgr_color(bgr: tuple) -> npt.NDArray:
    """Convert BGR color to HSV color space.

    :param bgr: BGR color values (b,g,r)
    :type bgr: tuple
    :return: HSV color values
    :rtype: npt.NDArray
    """
    return cv2.cvtColor(numpy.uint8([[list(bgr)]]), cv2.COLOR_BGR2HSV_FULL)


def draw_rectangle_around_center(binary_image: npt.NDArray, x: int, y: int, width: int, height: int,
                                 value: int = 255) -> npt.NDArray:
    """Draw filled rectangle centered at given point.

    :param binary_image: Binary image to draw on
    :type binary_image: npt.NDArray
    :param x: Center x coordinate
    :type x: int
    :param y: Center y coordinate
    :type y: int
    :param width: Rectangle width
    :type width: int
    :param height: Rectangle height
    :type height: int
    :param value: Fill value for rectangle
    :type value: int
    :return: Image with drawn rectangle
    :rtype: npt.NDArray
    """
    if width <= 0 or height <= 0:
        return binary_image
    # Consider x and y as the center point of the interest and draw rectangle around it
    center = (int(x), int(y))  # Cast to int for safety
    pt1 = (center[0] - width // 2, center[1] - height // 2)
    pt2 = (center[0] + width // 2, center[1] + height // 2)
    return cv2.rectangle(img=binary_image, pt1=pt1, pt2=pt2, color=value, thickness=cv2.FILLED)


def clamp_bounding_rect(bounding_rect: cv2.typing.Rect, image_width: int, image_height: int) -> cv2.typing.Rect:
    """Clamp bounding rectangle to image boundaries.

    :param bounding_rect: Input bounding rectangle (x,y,w,h)
    :type bounding_rect: cv2.boundingRect
    :param image_width: Image width
    :type image_width: int
    :param image_height: Image height
    :type image_height: int
    :return: Clamped bounding rectangle
    :rtype: cv2.boundingRect
    """
    x, y, w, h = bounding_rect

    # Clamp the x and y values to be within the image boundaries
    x = max(0, min(x, image_width - 1))
    y = max(0, min(y, image_height - 1))

    # Adjust the width and height to ensure the rectangle stays within bounds
    if x + w > image_width:
        w = image_width - x
    if y + h > image_height:
        h = image_height - y

    return x, y, w, h


def rect_outside_image(bounding_rect: cv2.typing.Rect, image_width: int, image_height: int):
    """
    Check whether a bounding rectangle is completely outside an image.

    A bounding rectangle is considered outside if it has no overlapping
    area with the image. Rectangles that only touch the image border
    (zero-area intersection) are treated as outside.

    :param bounding_rect: Bounding rectangle to check (x, y, w, h)
    :type bounding_rect: CV2.BoundingRect
    :param image_width: Image width
    :type image_width: int
    :param image_height: Image height
    :type image_height: int
    :return: True if the bounding rectangle lies completely outside
             the image, False otherwise
    :rtype: bool
    """
    x, y, w, h = bounding_rect

    # Rectangle edges
    rect_left = x
    rect_right = x + w
    rect_top = y
    rect_bottom = y + h

    # Image edges
    img_left = 0
    img_right = image_width
    img_top = 0
    img_bottom = image_height

    # Completely outside if one separating axis exists
    return (
            rect_right <= img_left or  # left of image
            rect_left >= img_right or  # right of image
            rect_bottom <= img_top or  # above image
            rect_top >= img_bottom  # below image
    )


def sanity_checks_bounding_rects(bounding_rect: cv2.typing.Rect, image_width: int, image_height: int):
    """Check if bounding rectangle is valid for image dimensions.

    Check basic rules of a boundingRect to reject bad ones. Might happen if projections are done on objects
    that are out-of-view etc.

    :param bounding_rect: Bounding rectangle to check (x,y,w,h)
    :type bounding_rect: cv2.boundingRect
    :param image_width: Image width
    :type image_width: int
    :param image_height: Image height
    :type image_height: int
    :return: True if rules have been passed, False otherwise
    :rtype: bool
    """
    # Check if ROI starts out of bounds - In that case, we'll skip this Object Hypothesis
    if bounding_rect[0] > image_width or bounding_rect[1] > image_height:
        return False

    # Check if the estimated Width and Height of the BB are even bigger than the image
    if bounding_rect[2] > image_width or bounding_rect[3] > image_height:
        return False

    return True


def adjust_roi(image: npt.NDArray, roi: tuple, offset: int) -> tuple:
    """ Adjusts the ROI by a given offset while respecting image boundaries, keeping the same center point.

    :param image: The image (OpenCV format).
    :type image: npt.NDArray
    :param roi: A tuple (x, y, width, height) representing the bounding box.
    :type roi: tuple
    :param offset: The amount by which to grow or shrink the ROI (can be negative).
    :type offset: int
    :return: A tuple (new_x, new_y, new_width, new_height) representing the adjusted ROI.
    :rtype: tuple
    """
    x, y, width, height = roi

    # Calculate the center of the current ROI
    center_x = x + width // 2
    center_y = y + height // 2

    # Calculate the new width and height
    new_width = max(1, width + 2 * offset)
    new_height = max(1, height + 2 * offset)

    # Calculate the new top-left position
    new_x = center_x - new_width // 2
    new_y = center_y - new_height // 2

    # Ensure the new ROI fits within the image boundaries
    if new_x < 0:
        new_x = 0
    if new_y < 0:
        new_y = 0
    if new_x + new_width > image.shape[1]:
        new_x = image.shape[1] - new_width
    if new_y + new_height > image.shape[0]:
        new_y = image.shape[0] - new_height

    # Adjust the width and height if ROI is at the boundary
    if new_x < 0:
        new_width += new_x
        new_x = 0
    if new_y < 0:
        new_height += new_y
        new_y = 0

    return new_x, new_y, new_width, new_height


def adjust_image_roi(image: npt.NDArray, image_roi: robokudo.types.cv.ImageROI, offset: int) -> None:
    """Adjusts the ImageROI's ROI by a given offset while respecting image boundaries,
    keeping the same center point. This method uses the adjust_roi function.

    :param image: The image this ROI is relative to. Necessary to respect the boundaries properly.
    :type image: npt.NDArray
    :param image_roi: An object of type ImageROI.
    :type image_roi: robokudo.types.cv.ImageROI
    :param offset: The amount by which to grow or shrink the ROI (can be negative).
    :type offset: int
    :return: None. The ImageROI's ROI is adjusted in place.
    """
    # Extract the current ROI as a tuple (x, y, width, height)
    roi_tuple = (image_roi.roi.pos.x, image_roi.roi.pos.y, image_roi.roi.width, image_roi.roi.height)

    # Use the adjust_roi function to get the new ROI
    new_x, new_y, new_width, new_height = adjust_roi(image, roi_tuple, offset)

    # Update the ImageROI object with the new values
    image_roi.roi.pos.x = new_x
    image_roi.roi.pos.y = new_y
    image_roi.roi.width = new_width
    image_roi.roi.height = new_height


def adjust_mask(mask: npt.NDArray, offset: int, fill_value: int = 0) -> npt.NDArray:
    """
    Adjusts the mask by a given offset. When expanding, the new areas are filled
    with the specified fill value.

    :param mask: The mask corresponding to the ROI (same dimensions as the ROI).
    :type mask: npt.NDArray
    :param offset: The amount by which to grow or shrink the mask (can be negative).
    :type offset: int
    :param fill_value: The value to fill new areas when expanding the mask.
    :type fill_value: int
    :return: The adjusted mask.
    :rtype: npt.NDArray
    """
    height, width = mask.shape

    # Calculate the new dimensions for the mask
    new_width = max(1, width + 2 * offset)
    new_height = max(1, height + 2 * offset)

    if offset > 0:
        # Growing the mask
        new_mask = numpy.full((new_height, new_width), fill_value, dtype=mask.dtype)
        new_mask[offset:offset + height, offset:offset + width] = mask
    elif offset < 0:
        # Shrinking the mask
        new_mask = mask[-offset:-offset + new_height, -offset:-offset + new_width]
    else:
        new_mask = mask

    return new_mask
