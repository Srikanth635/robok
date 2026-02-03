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

import robokudo.types.core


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

    def __init__(self):
        """Initialize pose with empty translation and rotation."""
        super().__init__()
        self.rotation = list()  # quaternion in x,y,z,w order.
        self.translation = list()  # translation in x,y,z order.


class Position(robokudo.types.core.Type):
    """3-DOF position representation.

    Represents a 3-degree-of-freedom position with:
    * 3D translation (x,y,z)

    :ivar translation: 3D translation [x,y,z]
    :type translation: list[float]
    """

    def __init__(self):
        """Initialize position with empty translation."""
        super().__init__()
        self.translation = list()  # translation in x,y,z order.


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

    def __init__(self):
        """Initialize stamped pose with empty frame and timestamp."""
        super().__init__()
        self.frame = str()
        self.timestamp = int(0)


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

    def __init__(self):
        """Initialize stamped position with empty frame and timestamp."""
        super().__init__()
        self.frame = str()
        self.timestamp = int(0)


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

    def __init__(self):
        """Initialize transform with empty frames and timestamp."""
        super().__init__()
        self.child_frame = str()
