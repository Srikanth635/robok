from dataclasses import dataclass


@dataclass
class CameraConfig:
    # camera
    interface_type = "UnrealVisionBridge"