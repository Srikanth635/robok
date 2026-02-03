"""Annotation types for robokudo.

This module provides various annotation types used for object classification,
semantic information, location data, geometric shapes, and pose information.
All annotation types inherit from the base Annotation class.
"""

import numpy as np

import robokudo.types.core
import robokudo.types.cv
import robokudo.types.tf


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
    def __init__(self):
        super().__init__()
        self.classification_type = str("")  # INSTANCE or CLASS or SHAPE
        self.classname = str("")
        self.confidence = 0.0
        self.class_id = 0


class SemanticColor(robokudo.types.core.Annotation):
    """Semantic color annotation.

    This class represents semantic color information, including the color name
    and its ratio/proportion in the annotated object or region.

    :ivar color: Name of the color
    :type color: str
    :ivar ratio: Proportion/ratio of this color in the object/region
    :type ratio: float
    """
    def __init__(self):
        super().__init__()
        self.color = str("")
        self.ratio = 0.0
        
        
class LocationAnnotation(robokudo.types.core.Annotation):
    """Location annotation for objects.

    This class represents a named location in the environment.

    :ivar name: Name of the location
    :type name: str
    """
    def __init__(self):
        super().__init__()
        self.name = str("")


class Plane(robokudo.types.core.Annotation):
    """Plane annotation for surface detection.

    This class represents a detected plane in 3D space, including its model
    parameters and inlier points.

    :ivar model: 4-dimensional plane equation parameters [a, b, c, d] for ax + by + cz + d = 0
    :type model: list
    :ivar inliers: List of point indices that belong to this plane
    :type inliers: list
    """
    def __init__(self):
        super().__init__()
        self.model = []  # 4-dim list
        self.inliers = []  # List of pointcloud indices


class Shape(robokudo.types.core.Annotation):
    """Base class for shape annotations.

    This class serves as a base for specific shape types like Cuboid and Sphere.

    :ivar inliers: List of point indices that belong to this shape
    :type inliers: list
    :ivar type: Type of the shape (e.g., 'Cuboid', 'Sphere')
    :type type: str
    """
    def __init__(self):
        super().__init__()
        self.inliers = []  # List of pointcloud indices
        self.type = ''  # Can be Cuboid, Sphere, etc.


class Cuboid(Shape):
    """Cuboid shape annotation.

    This class represents a cuboid shape defined by three plane equations.

    :ivar model: Three plane equations defining the cuboid, shape (3,4)
    :type model: list
    """
    def __init__(self):
        super().__init__()
        self.model = []  # Has shape (3,4) - 3 plane equations


class Sphere(Shape):
    """Sphere shape annotation.

    This class represents a sphere shape defined by its center and radius.

    :ivar radius: Radius of the sphere
    :type radius: float
    :ivar center: Center coordinates of the sphere
    :type center: numpy.ndarray
    """
    def __init__(self):
        super().__init__()
        self.radius = 0.0  # Radius of sphere shape
        self.center = np.zeros(3)  # ndarray with shape (3,) represents a single coordinate   


# Usually a 2D histogram containing hue and saturation
class ColorHistogram(robokudo.types.core.Annotation):
    """Color histogram annotation.

    This class represents a 2D color histogram, typically containing hue and
    saturation information.

    :ivar hist: 2D histogram array
    :type hist: numpy.ndarray
    :ivar normalized: Whether the histogram is normalized
    :type normalized: bool
    """
    def __init__(self):
        super().__init__()
        self.hist = None
        self.normalized = False


class PoseAnnotation(robokudo.types.tf.Pose, robokudo.types.core.Annotation):
    """Pose annotation combining transform and annotation functionality.

    This class inherits from both Pose and Annotation to provide pose information
    as an annotation type.
    """
    pass


class PositionAnnotation(robokudo.types.tf.Position, robokudo.types.core.Annotation):
    """Position annotation combining position and annotation functionality.

    This class inherits from both Position and Annotation to provide position
    information as an annotation type.
    """
    pass


class StampedPoseAnnotation(robokudo.types.tf.StampedPose, robokudo.types.core.Annotation):
    """Timestamped pose annotation.

    This class combines timestamped pose information with annotation functionality.
    """
    pass


class StampedPositionAnnotation(robokudo.types.tf.StampedPosition, robokudo.types.core.Annotation):
    """Timestamped position annotation.

    This class combines timestamped position information with annotation functionality.
    """
    pass


class StampedTransformAnnotation(robokudo.types.tf.StampedTransform, robokudo.types.core.Annotation):
    """Timestamped transform annotation.

    This class combines timestamped transform information with annotation functionality.
    """
    pass


class Encoding(robokudo.types.core.Annotation):
    """An abstract Encoding Type.

    This class represents various types of encodings such as feature vectors,
    latent space representations, or other variables.

    :ivar encoding: The encoded representation
    :type encoding: Any
    """
    def __init__(self):
        super().__init__()
        self.encoding = None

class BoundingBox3DAnnotation(robokudo.types.cv.BoundingBox3D, robokudo.types.core.Annotation):
    """3D bounding box annotation.

    This class combines 3D bounding box functionality with annotation capabilities.
    """
    pass

class CloudAnnotation(robokudo.types.cv.Points3D, robokudo.types.core.Annotation):
    """Point cloud annotation.

    This class combines 3D point cloud functionality with annotation capabilities.
    """
    pass
    
class SpatiallyNearestAnnotation(robokudo.types.core.Annotation):
    """
    Annotation to describe the spatially nearest object to the camera.
    Supposed to be unique for an amount of objects or humans.
    """
    def __init__(self):
        super().__init__()

class TextAnnotation(robokudo.types.core.Annotation):
    """Text annotation."""
    def __init__(self):
        super().__init__()
        self.text = str("")
