import robokudo.types.core


class Pose(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.rotation = list()  # quaternion in x,y,z,w order.
        self.translation = list()  # translation in x,y,z order.


class Position(robokudo.types.core.Type):
    def __init__(self):
        super().__init__()
        self.translation = list()  # translation in x,y,z order.


class StampedPose(Pose):
    def __init__(self):
        super().__init__()
        self.frame = str()
        self.timestamp = 0


class StampedPosition(Position):
    def __init__(self):
        super().__init__()
        self.frame = str()
        self.timestamp = 0


class StampedTransform(StampedPose):
    def __init__(self):
        super().__init__()
        self.child_frame = str()
