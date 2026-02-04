"""Computer vision types for Robokudo.

This module provides types for computer vision operations including:

* 2D and 3D point representations
* Rectangle and region of interest definitions
* 3D bounding box specifications

The types support integration with:
* OpenCV for image processing
* Open3D for point cloud handling
* Transform system for poses
"""
from dataclasses import dataclass, field

import numpy.typing as npt
import open3d as o3d

import robokudo.types.core
import robokudo.types.tf


@dataclass
class Point2D(robokudo.types.core.Type):
    """2D point representation.

    Represents a point in 2D image coordinates.

    :ivar x: X coordinate
    :type x: int
    :ivar y: Y coordinate
    :type y: int
    """
    x: int = 0
    y: int = 0


@dataclass
class Points3D(robokudo.types.core.Type):
    """3D point cloud container.

    Wraps an Open3D point cloud for 3D point operations.

    :ivar points: Open3D point cloud object
    :type points: o3d.geometry.PointCloud
    """
    points: o3d.geometry.PointCloud = None  # o3d.geometry.PointCloud


@dataclass
class Rect(robokudo.types.core.Type):
    """2D rectangle representation.

    Defines a rectangle by its top-left corner position and dimensions.

    :ivar pos: Top-left corner position
    :type pos: Point2D
    :ivar width: Rectangle width in pixels
    :type width: int
    :ivar height: Rectangle height in pixels
    :type height: int
    """
    pos: Point2D = field(default_factory=Point2D)  # Position top left
    width: int = 0
    height: int = 0


@dataclass
class ImageROI(robokudo.types.core.Type):
    """Image region of interest.

    Defines a region of interest in an image using:
    * Binary mask for arbitrary shapes
    * Rectangle for bounding region

    :ivar mask: Binary mask image
    :type mask: numpy.ndarray
    :ivar roi: Rectangular region
    :type roi: Rect
    """
    mask: npt.NDArray = None  # Should be an OpenCV image
    roi: Rect = field(default_factory=Rect)


@dataclass
class BoundingBox3D(robokudo.types.core.Type):
    """3D oriented bounding box.

    Represents a 3D box with:
    * Dimensions along each axis
    * 6-DOF pose defining orientation and position

    :ivar x_length: Box length along x-axis
    :type x_length: float
    :ivar y_length: Box length along y-axis
    :type y_length: float
    :ivar z_length: Box length along z-axis
    :type z_length: float
    :ivar pose: Box pose in 3D space
    :type pose: robokudo.types.tf.Pose
    """

    x_length: float = 0.0
    y_length: float = 0.0
    z_length: float = 0.0
    pose: robokudo.types.tf.Pose = field(default_factory=robokudo.types.tf.Pose)
