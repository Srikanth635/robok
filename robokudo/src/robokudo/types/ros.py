"""ROS message type definitions.

This module provides Python class representations of common ROS message types.
These classes are used to maintain compatibility with ROS message structures
while working in pure Python environments.

The module includes:

* Standard ROS header
* Camera-related message types
* Region of interest definitions
"""

import robokudo.types.core


class Header(robokudo.types.core.Type):
    """ROS message header type.

    Standard ROS message header containing sequence number, timestamp,
    and coordinate frame information.

    :ivar seq: Sequence number
    :type seq: int
    :ivar frame_id: Coordinate frame identifier
    :type frame_id: str
    :ivar stamp: Time stamp in seconds
    :type stamp: float
    """

    def __init__(self):
        """Initialize header with default values."""
        self.seq = 0
        self.frame_id = str("")
        self.stamp = 0.0


class RegionOfInterest(robokudo.types.core.Type):
    """ROS region of interest message type.

    Defines a rectangular region within an image.

    :ivar x_offset: X coordinate of top-left corner
    :type x_offset: int
    :ivar y_offset: Y coordinate of top-left corner
    :type y_offset: int
    :ivar height: Height of region in pixels
    :type height: int
    :ivar width: Width of region in pixels
    :type width: int
    :ivar do_rectify: Whether to rectify the region
    :type do_rectify: bool
    """

    def __init__(self):
        """Initialize ROI with default values."""
        self.x_offset = 0
        self.y_offset = 0
        self.height = 0
        self.width = 0
        self.do_rectify = False


class CameraInfo(robokudo.types.core.Type):
    """ROS camera calibration and metadata message type.

    Contains camera calibration data and image metadata including:
    * Image dimensions
    * Distortion model and parameters
    * Camera matrices (K, R, P)
    * ROI and binning information

    :ivar header: Message header
    :type header: Header
    :ivar height: Image height in pixels
    :type height: int
    :ivar width: Image width in pixels
    :type width: int
    :ivar distortion_model: Name of distortion model
    :type distortion_model: str
    :ivar D: Distortion parameters
    :type D: list[float]
    :ivar K: Intrinsic camera matrix (3x3)
    :type K: list[float]
    :ivar R: Rotation matrix (3x3)
    :type R: list[float]
    :ivar P: Projection matrix (3x4)
    :type P: list[float]
    :ivar binning_x: Horizontal binning factor
    :type binning_x: int
    :ivar binning_y: Vertical binning factor
    :type binning_y: int
    :ivar roi: Region of interest
    :type roi: RegionOfInterest
    """

    def __init__(self):
        """Initialize camera info with default values."""
        self.header = Header()
        self.height = 0
        self.width = 0
        self.distortion_model = str("")
        self.D = []  # list of floats
        self.K = []  # 9-dim list of floats
        self.R = []  # 9-dim list of floats
        self.P = []  # 12-dim list of floats
        self.binning_x = 0
        self.binning_y = 0
        self.roi = RegionOfInterest()
