import sys

import robokudo.io.camera_interface
import robokudo.io.storage_reader_interface


class CollectionReader(object):
    def __init__(self, camera_config):
        self.camera_interface = None
        self.camera_config = camera_config

    # Hardcoded for now
    def init(self):
        if self.camera_config.interface_type == "Kinect":
            self.camera_interface = robokudo.io.camera_interface.KinectCameraInterface(self.camera_config)
        elif self.camera_config.interface_type == "UnrealVisionBridge":
            self.camera_interface = robokudo.io.camera_interface.UnrealVisionBridgeInterface(self.camera_config)
        elif self.camera_config.interface_type == "StorageReader":
            self.camera_interface = robokudo.io.storage_reader_interface.StorageReaderInterface(self.camera_config)
        else:
            print(f"Unknown Camera interface type supplied: {self.camera_config.interface_type}")
            sys.exit(1)
