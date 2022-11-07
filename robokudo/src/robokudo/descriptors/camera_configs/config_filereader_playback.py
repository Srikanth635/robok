from dataclasses import dataclass


@dataclass
class CameraConfig:
    # camera
    interface_type = "FileReader"

    # shall we loop after iterating over a directory?
    loop = True

    # Files for the FileReaderInterface should be in a ROS package
    # If you don't want that, leave target_ros_package to None and define target_dir
    # either absolute or relative to your executable.
    target_ros_package = None
    # If target_ros_package is None, try to load target_dir directly.
    # Otherwise, append target_dir to target_ros_package and load the files from there.
    target_dir = "/tmp"
