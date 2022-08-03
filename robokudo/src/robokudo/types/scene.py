import robokudo.types.core
import robokudo.types.annotation
import robokudo.types.cv


class ObjectHypothesis(robokudo.types.core.IdentifiableAnnotation):
    def __init__(self):
        super(ObjectHypothesis, self).__init__()
        self.annotations = []
        self.points = None  # o3d.geometry.PointCloud
        self.point_indices = []  # regular python list
        self.centroid = []  # rs.pcl.ClusterPoints

        self.roi = robokudo.types.cv.ImageROI()


class DummyHypothesis(robokudo.types.core.IdentifiableAnnotation):
    def __init__(self):
        super(DummyHypothesis, self).__init__()
        self.goal = None
        self.result = None
