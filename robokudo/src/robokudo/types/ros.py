"""ROS message type definitions.

This module provides Python class representations of common ROS message types.
These classes are used to maintain compatibility with ROS message structures
while working in pure Python environments.

The module includes:

* Standard ROS header
* Camera-related message types
* Region of interest definitions
"""
from dataclasses import dataclass, field

import robokudo.types.core


@dataclass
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

    seq: int = 0
    frame_id: str = str("")
    stamp: float = 0.0


@dataclass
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

    x_offset: int = 0
    y_offset: int = 0
    height: int = 0
    width: int = 0
    do_rectify: bool = False


@dataclass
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

    header: Header = field(default_factory=Header)
    height: int = 0
    width: int = 0
    distortion_model: str = str("")
    D: list = field(default_factory=list)  # list of floats
    K: list = field(default_factory=list)  # 9-dim list of floats
    R: list = field(default_factory=list)  # 9-dim list of floats
    P: list = field(default_factory=list)  # 12-dim list of floats
    binning_x: int = 0
    binning_y: int = 0
    roi: RegionOfInterest = field(default_factory=RegionOfInterest)
