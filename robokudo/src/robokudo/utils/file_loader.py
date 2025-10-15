import logging
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


# import rospkg


class FileLoader:
    """
    A helper class to look up filenames, especially in conjunction with ROS paths.
    """

    def __init__(self):
        self.logger = logging.getLogger(self.__class__.__name__)

    def get_ros_pkg_path(self, ros_pkg_name: str) -> Path:
        """
        Get a Path object to a ROS2 package given the name

        Throws OSError if ROS2 package can't be found.

        :param ros_pkg_name: name of a ros2 package
        :return: path object with the ros2 package path
        """
        try:
            package_path = Path(get_package_share_directory(ros_pkg_name))
        except:
            raise OSError(f"ROS2 package with name '{ros_pkg_name}' does not exist")
        else:
            return package_path

    def get_path_to_file_in_ros_package(self, ros_pkg_name: str, relative_path: str) -> Path:
        """
        Get a Path object to a given the filename inside a ROS package. Please note, that relative_path should NOT
        start with '/', because then it would be considered as an absolute path from pathlib.Path.joinpath()

        Throws OSError if ROS package can't be found or relative_path in ROS package doesn't exist.

        :param ros_pkg_name: name of a ros package
        :param relative_path: the filename of the desired file, relative to the path of ros_pkg_name
        :return: path object to the desired file relative the ros package
        """
        ros_pkg_path = self.get_ros_pkg_path(ros_pkg_name=ros_pkg_name)

        full_path = ros_pkg_path.joinpath(relative_path)
        if not full_path.exists():
            raise OSError(f"The desired path {full_path} doesn't exist.")

        return full_path
