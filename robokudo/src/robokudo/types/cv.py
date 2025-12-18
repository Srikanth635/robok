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

import robokudo.types.core
import robokudo.types.tf


class Point2D(robokudo.types.core.Type):
    """2D point representation.

    Represents a point in 2D image coordinates.

    :ivar x: X coordinate
    :type x: int
    :ivar y: Y coordinate
    :type y: int
    """

    def __init__(self):
        """Initialize point at origin (0,0)."""
        super().__init__()
        self.x = 0
        self.y = 0


class Points3D(robokudo.types.core.Type):
    """3D point cloud container.

    Wraps an Open3D point cloud for 3D point operations.

    :ivar points: Open3D point cloud object
    :type points: o3d.geometry.PointCloud
    """

    def __init__(self):
        """Initialize with empty point cloud."""
        super().__init__()
        self.points = None  # o3d.geometry.PointCloud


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

    def __init__(self):
        """Initialize rectangle at origin with zero size."""
        super().__init__()
        self.pos = Point2D()  # Position top left
        self.width = 0
        self.height = 0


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

    def __init__(self):
        """Initialize with empty mask and zero-sized rectangle."""
        super().__init__()
        self.mask = None  # Should be an OpenCV image
        self.roi = Rect()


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

    def __init__(self):
        """Initialize box with zero size at identity pose."""
        super().__init__()
        self.x_length = 0.0
        self.y_length = 0.0
        self.z_length = 0.0
        self.pose = robokudo.types.tf.Pose()
