import robokudo_bt.types.core


class Point2D(robokudo_bt.types.core.Type):
    def __init__(self):
        super().__init__()
        self.x = 0
        self.y = 0


class Rect(robokudo_bt.types.core.Type):
    def __init__(self):
        super().__init__()
        self.pos = Point2D()  # Position top left
        self.width = 0
        self.height = 0


class ImageROI(robokudo_bt.types.core.Type):
    def __init__(self):
        super().__init__()
        self.mask = None  # Should be an OpenCV image
        self.roi = Rect()
