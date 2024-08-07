from dataclasses import dataclass

"""
Definitions files for RoboKudo.
Mainly used for constants and similar data that is necessary in several places of the program code.
"""
PACKAGE_NAME = "robokudo"
TEST_ROS_NODE_NAME = "robokudo_test"
NAME = "robokudo"


@dataclass
class Region3DWithName:
    name: str = ""
    position_x: float = 0.0
    position_y: float = 0.0
    position_z: float = 0.0
    orientation_x: float = 0.0
    orientation_y: float = 0.0
    orientation_z: float = 0.0
    orientation_w: float = 1.0
    x_size: float = 0.0
    y_size: float = 0.0
    z_size: float = 0.0
