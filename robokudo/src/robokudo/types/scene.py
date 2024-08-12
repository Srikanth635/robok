import robokudo.types.core
import robokudo.types.annotation
import robokudo.types.cv


class ObjectHypothesis(robokudo.types.core.IdentifiableAnnotation):
    def __init__(self):
        super().__init__()
        self.annotations = []
        self.points = None  # o3d.geometry.PointCloud
        self.point_indices = []  # regular python list
        # self.centroid = []

        self.roi = robokudo.types.cv.ImageROI()


class HumanHypothesis(ObjectHypothesis):
    """
    In contrast to ObjectHypothesis, we have many different aspects on a Object to annotate.
    Therefore, the semantics of self.points, self.centroid and self.roi on this Hypothesis are a bit different.
    These variables should always contain the maximum region of the person we have been able to detect so far.
    Examples:
      - When running only a face detection, they should be adjusted to the ROI for the face.
      - When running a full body detection + face detection,
        they should be adjusted to everything the full body detection and the face recognition was able to see.
        Basically a Union over the ROIs generated for both.
    In general, PersonHypotheses should rely more on Annotations and also annotate the individual detected features,
    like body parts or activities.
    """

    def __init__(self):
        super().__init__()
        self.goal = None
        self.result = None


class RegionHypothesis(robokudo.types.core.IdentifiableAnnotation):
    def __init__(self):
        super().__init__()
        self.annotations = []
        self.points = None  # o3d.geometry.PointCloud
        self.name = ""  # name of region
