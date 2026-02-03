"""
Common Analysis Structure (CAS) for RoboKudo.

This module provides the core data structure used throughout RoboKudo for storing
and managing data during pipeline execution. The CAS (Common Analysis Structure)
holds sensor data, annotations, and other information that is shared between
annotators.

The module provides:

* Standard view definitions for common data types
* Methods for storing and retrieving data
* Support for annotations and filtering
* Timestamp management
"""

import copy
from dataclasses import dataclass, field
import datetime
import time
from typing import Any

from robokudo.types.core import Annotation


class CASViews:
    """
    Standard view definitions for the Common Analysis Structure.

    This class defines the standard keys used to store and access different types
    of data in the CAS. These keys ensure consistent access to common data types
    like images, point clouds, and camera information.

    :cvar COLOR_IMAGE: RGB image data
    :type COLOR_IMAGE: str
    :cvar DEPTH_IMAGE: Depth image data
    :type DEPTH_IMAGE: str
    :cvar COLOR2DEPTH_RATIO: Scale factors to match color and depth image resolutions
    :type COLOR2DEPTH_RATIO: str
    :cvar CAM_INFO: ROS camera info message
    :type CAM_INFO: str
    :cvar CAM_INTRINSIC: Open3D pinhole camera intrinsic model for RGB
    :type CAM_INTRINSIC: str
    :cvar PC_CAM_INTRINSIC: Camera intrinsic used for point cloud generation
    :type PC_CAM_INTRINSIC: str
    :cvar CLOUD: Point cloud data
    :type CLOUD: str
    :cvar CLOUD_ORGANIZED: Organized point cloud data
    :type CLOUD_ORGANIZED: str
    :cvar TIMESTAMP: CAS creation timestamp
    :type TIMESTAMP: str
    :cvar QUERY: Query information
    :type QUERY: str
    :cvar VIEWPOINT_CAM_TO_WORLD: Camera to world transform
    :type VIEWPOINT_CAM_TO_WORLD: str
    :cvar VIEWPOINT_WORLD_TO_CAM: World to camera transform
    :type VIEWPOINT_WORLD_TO_CAM: str
    :cvar PLANE: Plane information (TODO: should be a plane annotation)
    :type PLANE: str
    :cvar OBJECT_IMAGE: Object image data
    :type OBJECT_IMAGE: str
    :cvar OBJECT_COLOR_MAP: Object color mapping data
    :type OBJECT_COLOR_MAP: str
    """

    COLOR_IMAGE = "color_image"
    DEPTH_IMAGE = "depth_image"
    COLOR2DEPTH_RATIO = "color2depth_ratio"  # How do i have to scale the COLOR image to get the resolution of the DEPTH?
    # Example: 1280x960 RGB, 640x480 DEPTH -> 0.5 along X and Y
    # Format: (x,y)
    CAM_INFO = "cam_info"  # this is the cam info message coming from ROS
    CAM_INTRINSIC = "cam_intrinsic"  # Here the camera driver should put a o3d pinhole camera intrinsic model.
    # for now: RGB
    PC_CAM_INTRINSIC = "pc_cam_intrinsic"  # This houses the cam intrinsic that has been used to generate a cloud
    CLOUD = "cloud"
    CLOUD_ORGANIZED = "cloud_organized"
    TIMESTAMP = "timestamp"  # this is the timestamp when the CAS has been created.
    # for the timestamp of the percept, you should look into the cam info
    QUERY = "query"
    VIEWPOINT_CAM_TO_WORLD = "viewpoint_cam_to_world"
    VIEWPOINT_WORLD_TO_CAM = "viewpoint_world_to_cam"

    # TODO this should rather be a plane annotation. We might have multiple planes.
    PLANE = "plane"

    OBJECT_IMAGE = "object_image"
    OBJECT_COLOR_MAP = "object_color_map"


@dataclass
class CAS:
    """
    The main data representation in RoboKudo.

    This class provides the central data structure used by annotators to store and
    retrieve information. Each pipeline has its own CAS instance that maintains
    views (singular data like sensor readings) and annotations (multiple descriptors
    of the same data).

    :ivar timestamp: Unix timestamp when this CAS was created
    :type timestamp: float
    :ivar timestamp_readable: Human readable timestamp string
    :type timestamp_readable: str
    :ivar views: Dictionary storing view data
    :type views: dict
    :ivar annotations: List of annotations
    :type annotations: list
    """

    timestamp: float = field(default_factory=time.time)
    timestamp_readable: str = field(init=False)

    # Views hold data that is typically singular for a single CAS.
    # This is for example the sensor data, the cam info and cloud which are read from the sensors
    views: dict[str, Any] = field(default_factory=dict)

    # Annotations are describing certain parts of the acquired sensor data.
    # In contrast to views, multiple annotations can exist for the same 'thing' in the data.
    annotations: list[Annotation] = field(default_factory=list)

    def __post_init__(self):
        dt_timestamp = datetime.datetime.fromtimestamp(self.timestamp)
        self.timestamp_readable = dt_timestamp.strftime('%Y-%m-%d %H:%M:%S')

    # TODO Revisit this later on to check if we rename this to get_ref and get to be complied with set
    def get(self, view_name: str) -> Any:
        """
        Get a view by name.

        :param view_name: Name of the view to retrieve
        :type view_name: str
        :return: The view data
        :rtype: Any
        """
        return self.views[view_name]

    def contains(self, view_name: str) -> bool:
        """
        Check if a view exists.

        :param view_name: Name of the view to check
        :type view_name: str
        :return: True if the view exists
        :rtype: bool
        """
        return view_name in self.views

    def get_copy(self, view_name: str) -> Any:
        """
        Get a deep copy of a view.

        :param view_name: Name of the view to copy
        :type view_name: str
        :return: Deep copy of the view data
        :rtype: Any
        """
        return copy.deepcopy(self.views[view_name])

    def set(self, view_name: str, value: Any) -> None:
        """
        Put data in the CAS index by a given view name. This method will make a deepcopy of value.

        :param view_name: The name of the view which should be selected from constants in the CASView class.
        :type view_name: str
        :param value: The value that will be placed in the CAS under view_name by making a deepcopy of it.
        :type value: Any
        """
        self.views[view_name] = copy.deepcopy(value)

    def set_ref(self, view_name: str, value: Any) -> None:
        """
        Put data in the CAS index by a given view name. In contrast to set(), this will not make a copy but just
        does an assignment.

        :param view_name: The name of the view which should be selected from constants in the CASView class.
        :type view_name: str
        :param value: The value that will be placed in the CAS under view_name by making assigning it.
        :type value: Any
        """
        self.views[view_name] = value

    @staticmethod
    def filter_by_type(type_to_include: type, input_list: list) -> list:
        """
        Filter a list to include only objects of a specific type.

        :param type_to_include: Type to filter for
        :type type_to_include: type
        :param input_list: List to filter
        :type input_list: list
        :return: Filtered list containing only objects of the specified type
        :rtype: list
        """
        return [element for element in input_list if isinstance(element, type_to_include)]

    def filter_annotations_by_type(self, type_to_include: type) -> list:
        """
        Filter annotations to include only those of a specific type.

        :param type_to_include: Type to filter for
        :type type_to_include: type
        :return: Filtered list of annotations
        :rtype: list
        """
        return CAS.filter_by_type(type_to_include, self.annotations)

    @staticmethod
    def _filter_objects(objects: list, criteria: dict[str, tuple[str, Any]]) -> list:
        """
        Filters a list of objects based on specified criteria.

        :param objects: List of objects to be filtered.
        :type objects: list
        :param criteria: A dictionary where keys are attribute names and values are tuples containing
                         the comparison operator as a string ("==", ">", "<", ">=", "<=") and the value to compare against.
        :type criteria: dict
        :return: Filtered list of objects matching all criteria
        :rtype: list
        """

        def matches_criteria(obj):
            for attr, (op, value) in criteria.items():
                attr_value = getattr(obj, attr, None)
                if not compare(attr_value, op, value):
                    return False
            return True

        def compare(attr_value, op, value):
            if op == "==":
                return attr_value == value
            elif op == ">":
                return attr_value > value
            elif op == "<":
                return attr_value < value
            elif op == ">=":
                return attr_value >= value
            elif op == "<=":
                return attr_value <= value
            else:
                raise ValueError(f"Unsupported operator: {op}")

        return [obj for obj in objects if matches_criteria(obj)]

    def filter_by_type_and_criteria(self, type_to_include: type, input_list: list, criteria: dict) -> list:
        """
        Filters a list of objects based on specified criteria. Objects must be of type 'type_to_include'

        :param type_to_include: All the returned objects must be of this type.
        :type type_to_include: type
        :param input_list: List of objects to be filtered.
        :type input_list: list
        :param criteria: A dictionary where keys are attribute names and values are tuples containing
                         the comparison operator as a string ("==", ">", "<", ">=", "<=") and the value to compare against.
        :type criteria: dict
        :return: A list of objects of type 'type_to_include' that match all specified attribute values.
        :rtype: list
        """
        annotations = self.filter_by_type(type_to_include, input_list)
        return self._filter_objects(annotations, criteria)
