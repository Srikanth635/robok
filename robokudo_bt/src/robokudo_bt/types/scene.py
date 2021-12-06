import robokudo_bt.types.core
import robokudo_bt.types.annotation


class ObjectHypothesis(robokudo_bt.types.core.Identifiable):
    def __init__(self):
        super(ObjectHypothesis, self).__init__()
        self.annotations = []
        self.points = None  # TODO : rs.pcl.ClusterPoints
        self.centroid = []  # rs.pcl.ClusterPoints

        self.rois = None  # rs.cv.ImageROI
        # self.source = str("")
