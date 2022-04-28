from dataclasses import dataclass


@dataclass
class CameraConfig:
    # camera
    interface_type = "StorageReader"

    # mongo
    loop = True

    # tf
    semantic_map = "semantic_map_iai_kitchen.yaml"