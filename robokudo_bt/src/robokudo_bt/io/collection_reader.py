import robokudo_bt.io.camera_interface


class CollectionReader(object):
    def __init__(self):
        self.interface_type = ""
        self.camera_interface = None

    # Hardcoded for now
    def init(self):
        self.interface_type = "Kinect"
        self.camera_interface = robokudo_bt.io.camera_interface.KinectCameraInterface()
