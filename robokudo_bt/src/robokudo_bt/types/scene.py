import robokudo_bt.types.core
import robokudo_bt.types.annotation
import robokudo_bt.types.cv


class ObjectHypothesis(robokudo_bt.types.core.IdentifiableAnnotation):
    def __init__(self):
        super(ObjectHypothesis, self).__init__()
        self.annotations = []
        self.points = None # o3d.geometry.PointCloud
        self.point_indices = [] # regular python list
        self.centroid = []  # rs.pcl.ClusterPoints

        self.roi = robokudo_bt.types.cv.ImageROI()
