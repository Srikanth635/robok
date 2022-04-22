import sys

import robokudo.io.camera_interface
#import robokudo.io.storage_reader_interface


class CollectionReader(object):
    def __init__(self, interface_type: str):
        self.interface_type = interface_type
        self.camera_interface = None

    # Hardcoded for now
    def init(self):
        if self.interface_type == "Kinect":
            self.camera_interface = robokudo.io.camera_interface.KinectCameraInterface()
        elif self.interface_type == "UnrealVisionBridge":
            self.camera_interface = robokudo.io.camera_interface.UnrealVisionBridgeInterface()
        elif self.interface_type == "StorageReader":
            #self.camera_interface = robokudo.io.storage_reader_interface.StorageReaderInterface()
            pass
        else:
            print(f"Unknown Camera interface type supplied: {self.interface_type}")
            sys.exit(1)
