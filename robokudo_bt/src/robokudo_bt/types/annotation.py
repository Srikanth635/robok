import robokudo_bt.types.core


class Classification(robokudo_bt.types.core.Annotation):
    def __init__(self):
        super(Classification, self).__init__()
        self.classification_type = str("")  # INSTANCE or CLASS or SHAPE


class SemanticColor(robokudo_bt.types.core.Annotation):
    def __init__(self):
        super(SemanticColor, self).__init__()
        self.color = str("")
        self.ratio = 0.0


class Plane(robokudo_bt.types.core.Annotation):
    def __init__(self):
        super(Plane, self).__init__()
        self.model = []  # 4-dim list
        self.inliers = []  # List of pointcloud indices
