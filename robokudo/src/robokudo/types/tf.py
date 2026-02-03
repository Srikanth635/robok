"""Transform and pose types for Robokudo.

This module provides types for representing poses, positions, and transforms
in 3D space. It includes both timestamped and non-timestamped variants.

The module supports:

* 6-DOF poses (translation + rotation)
* 3-DOF positions (translation only)
* Reference frame specifications
* Timestamped variants
* Parent-child frame relationships
"""
from dataclasses import dataclass, field

import robokudo.types.core


@dataclass
class Pose(robokudo.types.core.Type):
    """6-DOF pose representation.

    Represents a full 6-degree-of-freedom pose with:
    * 3D translation (x,y,z)
    * 3D rotation as quaternion (x,y,z,w)

    :ivar rotation: Quaternion rotation [x,y,z,w]
    :type rotation: list[float]
    :ivar translation: 3D translation [x,y,z]
    :type translation: list[float]
    """
    rotation: list[float] = field(default_factory=list)  # quaternion in x,y,z,w order.
    translation: list[float] = field(default_factory=list)  # translation in x,y,z order.


@dataclass
class Position(robokudo.types.core.Type):
    """3-DOF position representation.

    Represents a 3-degree-of-freedom position with:
    * 3D translation (x,y,z)

    :ivar translation: 3D translation [x,y,z]
    :type translation: list[float]
    """
    translation: list[float] = field(default_factory=list)  # translation in x,y,z order.


@dataclass
class StampedPose(Pose):
    """Timestamped 6-DOF pose with reference frame.

    Extends Pose with:
    * Reference frame ID
    * Timestamp

    :ivar frame: Reference frame identifier
    :type frame: str
    :ivar timestamp: Time stamp in seconds
    :type timestamp: int
    :ivar rotation: Quaternion rotation [x,y,z,w]
    :type rotation: list[float]
    :ivar translation: 3D translation [x,y,z]
    :type translation: list[float]
    """
    frame: str = str("")
    timestamp: int = int(0)


@dataclass
class StampedPosition(Position):
    """Timestamped 3-DOF position with reference frame.

    Extends Position with:
    * Reference frame ID
    * Timestamp

    :ivar frame: Reference frame identifier
    :type frame: str
    :ivar timestamp: Time stamp in seconds
    :type timestamp: int
    :ivar translation: 3D translation [x,y,z]
    :type translation: list[float]
    """
    frame: str = str("")
    timestamp: int = int(0)


@dataclass
class StampedTransform(StampedPose):
    """Timestamped transform between coordinate frames.

    Extends StampedPose with:
    * Child frame ID for specifying transform target

    Used to represent coordinate transformations between frames.

    :ivar child_frame: Target frame identifier
    :type child_frame: str
    :ivar frame: Source frame identifier
    :type frame: str
    :ivar timestamp: Time stamp in seconds
    :type timestamp: float
    :ivar rotation: Quaternion rotation [x,y,z,w]
    :type rotation: list[float]
    :ivar translation: 3D translation [x,y,z]
    :type translation: list[float]
    """
    child_frame: str = str("")
