from dataclasses import dataclass
from enum import Enum

"""
Core definitions and constants for RoboKudo.

This module provides fundamental definitions and constants used throughout
the RoboKudo codebase. It includes:

* Package and node naming constants
* Base classes for spatial data structures
* Common type definitions

The definitions in this module are used to ensure consistency across
different parts of the system.
"""

#: The name of the RoboKudo package
PACKAGE_NAME = "robokudo"

#: The name used for RoboKudo test nodes
TEST_ROS_NODE_NAME = "robokudo_test"

#: The base name for RoboKudo
NAME = "robokudo"

#: Logging name constants for core RoboKudo functionality. Other RK packages may choose to use others!
LOGGING_IDENTIFIER_MAIN = PACKAGE_NAME
LOGGING_IDENTIFIER_MAIN_EXECUTABLE = "robokudo.main"
LOGGING_IDENTIFIER_QUERY = "robokudo.query"


@dataclass
class Region3DWithName:
    """
    A named 3D region with position, orientation and size.

    This class represents a 3D region in space with a name identifier.
    It includes position coordinates, quaternion orientation, and size
    dimensions.

    :ivar name: Identifier for this region
    :type name: str
    :ivar position_x: X coordinate of the region's position
    :type position_x: float
    :ivar position_y: Y coordinate of the region's position
    :type position_y: float
    :ivar position_z: Z coordinate of the region's position
    :type position_z: float
    :ivar orientation_x: X component of the quaternion orientation
    :type orientation_x: float
    :ivar orientation_y: Y component of the quaternion orientation
    :type orientation_y: float
    :ivar orientation_z: Z component of the quaternion orientation
    :type orientation_z: float
    :ivar orientation_w: W component of the quaternion orientation
    :type orientation_w: float
    :ivar x_size: Size of the region in X dimension
    :type x_size: float
    :ivar y_size: Size of the region in Y dimension
    :type y_size: float
    :ivar z_size: Size of the region in Z dimension
    :type z_size: float
    """

    class PoseType(Enum):
        EULER = "euler"
        QUATERNION = "quaternion"

    name: str = ""
    position_x: float = 0.0
    position_y: float = 0.0
    position_z: float = 0.0
    orientation_x: float = 0.0
    orientation_y: float = 0.0
    orientation_z: float = 0.0
    orientation_w: float = 1.0
    x_size: float = 0.0
    y_size: float = 0.0
    z_size: float = 0.0
    frame: str = ""
    pose_type: PoseType = PoseType.QUATERNION

