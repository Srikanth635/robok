import robokudo.types.core


class Header(robokudo.types.core.Type):
    def __init__(self):
        self.seq = 0
        self.frame_id = str("")
        self.stamp = 0.0


class RegionOfInterest(robokudo.types.core.Type):
    def __init__(self):
        self.x_offset = 0
        self.y_offset = 0
        self.height = 0
        self.width = 0
        self.do_rectify = False


class CameraInfo(robokudo.types.core.Type):
    def __init__(self):
        self.header = Header()
        self.height = 0
        self.width = 0
        self.distortion_model = str("")
        self.D = []  # list of floats
        self.K = []  # 9-dim list of floats
        self.R = []  # 9-dim list of floats
        self.P = []  # 12-dim list of floats
        self.binning_x = 0
        self.binning_y = 0
        self.roi = RegionOfInterest()
