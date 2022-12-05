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

    # If you have depth data to read from, please set the ratio in x,y here
    # If it's not set, (1,1) will be the default. Set to None if you don't have that.
    color2depth_ratio = (0.5, 0.5)

    # Define the prefix of all the files that shall be loaded into the FileReaderInterface
    filename_prefix = "rk_"

    # Apply kinect hack
    kinect_height_fix_mode = True