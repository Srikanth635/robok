import robokudo.types.core
import robokudo.types.tf


class Point2D(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.x = 0
        self.y = 0


class Points3D(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.points = None  # o3d.geometry.PointCloud


class Rect(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.pos = Point2D()  # Position top left
        self.width = 0
        self.height = 0


class ImageROI(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.mask = None  # Should be an OpenCV image
        self.roi = Rect()


class BoundingBox3D(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.x_length = 0.0
        self.y_length = 0.0
        self.z_length = 0.0

        self.pose = robokudo.types.tf.Pose()
