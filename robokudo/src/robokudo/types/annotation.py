"""Annotation types for robokudo.

This module provides various annotation types used for object classification,
semantic information, location data, geometric shapes, and pose information.
All annotation types inherit from the base Annotation class.
"""
from dataclasses import dataclass, field
from typing import Optional, Any

import numpy as np
import numpy.typing as npt

import robokudo.types.core
import robokudo.types.cv
import robokudo.types.tf


@dataclass
class Classification(robokudo.types.core.Annotation):
    """Classification annotation for objects.

    This class represents a classification result, including the type of classification
    (instance, class, or shape), the class name, confidence score, and class ID.

    :ivar classification_type: Type of classification (INSTANCE, CLASS, or SHAPE)
    :type classification_type: str
    :ivar classname: Name of the classified class
    :type classname: str
    :ivar confidence: Confidence score of the classification
    :type confidence: float
    :ivar class_id: Numeric identifier for the class
    :type class_id: int
    """
    classification_type: str = ""  # INSTANCE or CLASS or SHAPE
    classname: str = ""
    confidence: float = 0.0
    class_id: int = 0


@dataclass
class SemanticColor(robokudo.types.core.Annotation):
    """Semantic color annotation.

    This class represents semantic color information, including the color name
    and its ratio/proportion in the annotated object or region.

    :ivar color: Name of the color
    :type color: str
    :ivar ratio: Proportion/ratio of this color in the object/region
    :type ratio: float
    """
    color: str = ""
    ratio: float = 0.0


@dataclass
class LocationAnnotation(robokudo.types.core.Annotation):
    """Location annotation for objects.

    This class represents a named location in the environment.

    :ivar name: Name of the location
    :type name: str
    """
    name: str = ""


@dataclass
class Plane(robokudo.types.core.Annotation):
    """Plane annotation for surface detection.

    This class represents a detected plane in 3D space, including its model
    parameters and inlier points.

    :ivar model: 4-dimensional plane equation parameters [a, b, c, d] for ax + by + cz + d = 0
    :type model: list
    :ivar inliers: List of point indices that belong to this plane
    :type inliers: list
    """
    model: list[float] = field(default_factory=list)  # 4-dim list
    inliers: list[int] = field(default_factory=list)  # List of pointcloud indices


@dataclass
class Shape(robokudo.types.core.Annotation):
    """Base class for shape annotations.

    This class serves as a base for specific shape types like Cuboid and Sphere.

    :ivar inliers: List of point indices that belong to this shape
    :type inliers: list
    :ivar type: Type of the shape (e.g., 'Cuboid', 'Sphere')
    :type type: str
    """
    inliers: list[int] = field(default_factory=list)  # List of pointcloud indices
    type: str = ''  # Can be Cuboid, Sphere, etc.


@dataclass
class Cuboid(Shape):
    """Cuboid shape annotation.

    This class represents a cuboid shape defined by three plane equations.

    :ivar model: Three plane equations defining the cuboid, shape (3,4)
    :type model: list
    """
    model: list = field(default_factory=list)  # Has shape (3,4) - 3 plane equations


@dataclass
class Sphere(Shape):
    """Sphere shape annotation.

    This class represents a sphere shape defined by its center and radius.

    :ivar radius: Radius of the sphere
    :type radius: float
    :ivar center: Center coordinates of the sphere
    :type center: numpy.ndarray
    """
    radius: float = 0.0  # Radius of sphere shape
    center: npt.NDArray[np.float32] = field(
        default_factory=lambda: np.zeros(3))  # ndarray with shape (3,) represents a single coordinate


# Usually a 2D histogram containing hue and saturation
@dataclass
class ColorHistogram(robokudo.types.core.Annotation):
    """Color histogram annotation.

    This class represents a 2D color histogram, typically containing hue and
    saturation information.

    :ivar hist: 2D histogram array
    :type hist: numpy.ndarray
    :ivar normalized: Whether the histogram is normalized
    :type normalized: bool
    """
    hist: Optional[npt.NDArray] = None
    normalized: bool = False


@dataclass
class PoseAnnotation(robokudo.types.tf.Pose, robokudo.types.core.Annotation):
    """Pose annotation combining transform and annotation functionality.

    This class inherits from both Pose and Annotation to provide pose information
    as an annotation type.
    """
    pass


@dataclass
class PositionAnnotation(robokudo.types.tf.Position, robokudo.types.core.Annotation):
    """Position annotation combining position and annotation functionality.

    This class inherits from both Position and Annotation to provide position
    information as an annotation type.
    """
    pass


@dataclass
class StampedPoseAnnotation(robokudo.types.tf.StampedPose, robokudo.types.core.Annotation):
    """Timestamped pose annotation.

    This class combines timestamped pose information with annotation functionality.
    """
    pass


@dataclass
class StampedPositionAnnotation(robokudo.types.tf.StampedPosition, robokudo.types.core.Annotation):
    """Timestamped position annotation.

    This class combines timestamped position information with annotation functionality.
    """
    pass


@dataclass
class StampedTransformAnnotation(robokudo.types.tf.StampedTransform, robokudo.types.core.Annotation):
    """Timestamped transform annotation.

    This class combines timestamped transform information with annotation functionality.
    """
    pass


@dataclass
class Encoding(robokudo.types.core.Annotation):
    """An abstract Encoding Type.

    This class represents various types of encodings such as feature vectors,
    latent space representations, or other variables.

    :ivar encoding: The encoded representation
    :type encoding: Any
    """
    encoding: Any = None


@dataclass
class BoundingBox3DAnnotation(robokudo.types.cv.BoundingBox3D, robokudo.types.core.Annotation):
    """3D bounding box annotation.

    This class combines 3D bounding box functionality with annotation capabilities.
    """
    pass


@dataclass
class CloudAnnotation(robokudo.types.cv.Points3D, robokudo.types.core.Annotation):
    """Point cloud annotation.

    This class combines 3D point cloud functionality with annotation capabilities.
    """
    pass


@dataclass
class SpatiallyNearestAnnotation(robokudo.types.core.Annotation):
    """
    Annotation to describe the spatially nearest object to the camera.
    Supposed to be unique for an amount of objects or humans.
    """


@dataclass
class TextAnnotation(robokudo.types.core.Annotation):
    """Text annotation."""
    text = ""
