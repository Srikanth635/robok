"""
This is the camera config for a openCV camera without depth information.
"""
from dataclasses import dataclass
import cv2


@dataclass
class CameraConfig:
    """
    A config
    """
    # camera
    interface_type: str = "OpenCV"

    # device (integer for I/O device or path to image/video file) and flag
    # integer:  id of the video capturing device to open
    #           Use 0 to open default camera using default backend
    # string:   path to a video file
    #           path to image sequence (e.g. 'my/path/img_%02d.jpg').
    #               Note: First image needs number between 0 and 4 and the following numbers cannot contain any gaps.
    #           URL of video/camera stream or image
    device = 0
    api_preference = cv2.CAP_ANY  # preferred Capture API backends to use.

    # flag argument to use when retrieving/reading the frames
    device_driver_flag: int = 0

    # normalize/stabilise rgb image contrast/brightness
    normalize_rgb: bool = True

    # loop after iterating over all frames of the video file
    # > 0: number of repetitions before to stop
    # = 0: never loop
    # < 0: infinite loop
    # Note: Only works with a file as source
    loop_mode: int = -1

    # static depth image, which is used as depth image for all rgb images
    depth = None
    update_global_with_depth_parameter: bool = True

    # camera config as dict
    cam_info = None

    # camera intrinsic
    cam_intrinsic = None

    # if the resolution of the depth image differs from the color image, we need to define the factor for (x, y).
    color2depth_ratio = (1, 1)

    viewpoint_cam_to_world = None
