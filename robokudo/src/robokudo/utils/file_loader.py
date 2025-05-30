"""File path resolution utilities for RoboKudo.

This module provides utilities for resolving file paths in ROS packages.

:module: file_loader
:synopsis: File path resolution utilities for ROS packages
:moduleauthor: RoboKudo Team

:Dependencies:
    * pathlib
    * rospkg
    * logging
"""

import logging
from pathlib import Path

import rospkg


class FileLoader:
    """File path resolution helper for ROS packages.

    This class provides methods for resolving file paths in ROS packages.

    :ivar logger: Logger instance for this class
    :type logger: logging.Logger

    :Example:

    .. code-block:: python

        loader = FileLoader()
        pkg_path = loader.get_ros_pkg_path('my_package')
        file_path = loader.get_path_to_file_in_ros_package('my_package', 'config/params.yaml')
    """

    def __init__(self):
        """Initialize file loader with logger.

        :Example:

        .. code-block:: python

            loader = FileLoader()
        """
        self.logger = logging.getLogger(self.__class__.__name__)

    def get_ros_pkg_path(self, ros_pkg_name: str) -> Path:
        """Get path to ROS package.

        :param ros_pkg_name: Name of ROS package to find
        :type ros_pkg_name: str
        :return: Path to ROS package root
        :rtype: Path
        :raises OSError: If ROS package cannot be found

        :Example:

        .. code-block:: python

            pkg_path = loader.get_ros_pkg_path('my_package')
            assert pkg_path.exists()
        """
        rospack = rospkg.RosPack()
        try:
            package_path = Path(rospack.get_path(ros_pkg_name))
        except:
            raise OSError(f"ROS package with name '{ros_pkg_name}' does not exist")
        else:
            return package_path

    def get_path_to_file_in_ros_package(self, ros_pkg_name: str, relative_path: str) -> Path:
        """Get path to file within ROS package.

        :param ros_pkg_name: Name of ROS package containing file
        :type ros_pkg_name: str
        :param relative_path: Path to file relative to package root
        :type relative_path: str
        :return: Full path to file
        :rtype: Path
        :raises OSError: If package or file cannot be found

        :Example:

        .. code-block:: python

            file_path = loader.get_path_to_file_in_ros_package('my_package', 'config/params.yaml')
            assert file_path.exists()

        .. note::
            The relative_path should NOT start with '/' to avoid being treated
            as an absolute path by pathlib.Path.joinpath()
        """
        ros_pkg_path = self.get_ros_pkg_path(ros_pkg_name=ros_pkg_name)

        full_path = ros_pkg_path.joinpath(relative_path)
        if not full_path.exists():
            raise OSError(f"The desired path {full_path} doesn't exist.")

        return full_path
