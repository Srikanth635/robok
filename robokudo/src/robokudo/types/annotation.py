import numpy as np

import robokudo.types.core
import robokudo.types.cv
import robokudo.types.tf


class Classification(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.classification_type = str("")  # INSTANCE or CLASS or SHAPE
        self.classname = str("")
        self.confidence = 0.0
        self.class_id = 0


class SemanticColor(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.color = str("")
        self.ratio = 0.0
        
        
class LocationAnnotation(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.name = str("")


class Plane(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.model = []  # 4-dim list
        self.inliers = []  # List of pointcloud indices


class Shape(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.inliers = []  # List of pointcloud indices
        self.type = ''  # Can be Cuboid, Sphere, etc.


class Cuboid(Shape):
    def __init__(self):
        super().__init__()
        self.model = []  # Has shape (3,4) - 3 plane equations


class Sphere(Shape):
    def __init__(self):
        super().__init__()
        self.radius = 0.0  # Radius of sphere shape
        self.center = np.zeros(3)  # ndarray with shape (3,) represents a single coordinate   


# Usually a 2D histogram containing hue and saturation
class ColorHistogram(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.hist = None
        self.normalized = False


class PoseAnnotation(robokudo.types.tf.Pose, robokudo.types.core.Annotation):
    pass


class PositionAnnotation(robokudo.types.tf.Position, robokudo.types.core.Annotation):
    pass


class StampedPoseAnnotation(robokudo.types.tf.StampedPose, robokudo.types.core.Annotation):
    pass


class StampedPositionAnnotation(robokudo.types.tf.StampedPosition, robokudo.types.core.Annotation):
    pass


class StampedTransformAnnotation(robokudo.types.tf.StampedTransform, robokudo.types.core.Annotation):
    pass


class Encoding(robokudo.types.core.Annotation):
    """An abstract Encoding Type. Can be a Feature Vector, Latent space, variable etc...."""

    def __init__(self):
        super().__init__()
        self.encoding = None

class BoundingBox3DAnnotation(robokudo.types.cv.BoundingBox3D, robokudo.types.core.Annotation):
    pass

class CloudAnnotation(robokudo.types.cv.Points3D, robokudo.types.core.Annotation):
    pass
    
class SpatiallyNearestAnnotation(robokudo.types.core.Annotation):
    """
    Annotation to describe the spatially nearest object to the camera.
    Supposed to be unique for an amount of objects or humans.
    """
    def __init__(self):
        super().__init__()
