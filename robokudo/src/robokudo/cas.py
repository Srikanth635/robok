import copy
import datetime
import time


class CASViews:
    """
    Definition of the standard 'keys' for the data we want to store.
    """

    COLOR_IMAGE = "color_image"
    DEPTH_IMAGE = "depth_image"
    COLOR2DEPTH_RATIO = "color2depth_ratio" # How do i have to scale the COLOR image to get the resolution of the DEPTH?
                                            # Example: 1280x960 RGB, 640x480 DEPTH -> 0.5 along X and Y
                                            # Format: (x,y)
    CAM_INFO = "cam_info" # this is the cam info message coming from ROS
    CAM_INTRINSIC = "cam_intrinsic" # Here the camera driver should put a o3d pinhole camera intrinsic model.
                                    # for now: RGB
    PC_CAM_INTRINSIC = "pc_cam_intrinsic" # This houses the cam intrinsic that has been used to generate a cloud
    CLOUD = "cloud"
    CLOUD_ORGANIZED = "cloud_organized"
    TIMESTAMP = "timestamp" # this is the timestamp when the CAS has been created.
                            # for the timestamp of the percept, you should look into the cam info
    QUERY = "query"
    VIEWPOINT_CAM_TO_WORLD = "viewpoint_cam_to_world"
    VIEWPOINT_WORLD_TO_CAM = "viewpoint_world_to_cam"

    # TODO this should rather be a plane annotation. We might have multiple planes.
    PLANE = "plane"

    OBJECT_IMAGE = "object_image"
    OBJECT_COLOR_MAP = "object_color_map"


class CAS:
    """
    The main data representation in RoboKudo.
    Annotators can fetch information from it and should also assert back their information back to the CAS.
    Each pipeline has one CAS.
    """

    def __init__(self):
        self.timestamp = time.time()
        dt_timestamp = datetime.datetime.fromtimestamp(self.timestamp)
        self.timestamp_readable = dt_timestamp.strftime('%Y-%m-%d %H:%M:%S')
        # self.viewpoint = {} # this should be a VIEW now. see above for VIEWPOINT_*

        # Views hold data that is typically singular for a single CAS.
        # This is for example the sensor data, the cam info and cloud which are read from the sensors
        self.views = {}

        # Annotations are describing certain parts of the acquired sensor data.
        # In contrast to views, multiple annotations can exist for the same 'thing' in the data.
        self.annotations = []

    # TODO Revisit this later on to check if we rename this to get_ref and get to be complied with set
    def get(self, view_name: str):
        return self.views[view_name]

    def contains(self, view_name: str):
        return view_name in self.views

    def get_copy(self, view_name: str):
        return copy.deepcopy(self.views[view_name])

    def set(self, view_name: str, value):
        """
        Put data in the CAS index by a given view name. This method will make a deepcopy of value.

        :param view_name: The name of the view which should be selected from constants in the CASView class.
        :param value: The value that will be placed in the CAS under view_name by making a deepcopy of it.
        """
        self.views[view_name] = copy.deepcopy(value)

    def set_ref(self, view_name: str, value):
        """
        Put data in the CAS index by a given view name. In contrast to set(), this will not make a copy but just
        does an assignment.

        :param view_name: The name of the view which should be selected from constants in the CASView class.
        :param value: The value that will be placed in the CAS under view_name by making assigning it.
        """
        self.views[view_name] = value

    @staticmethod
    def filter_by_type(type_to_include, input_list):
        return [element for element in input_list if isinstance(element, type_to_include)]

    def filter_annotations_by_type(self, type_to_include):
        return CAS.filter_by_type(type_to_include, self.annotations)

    @staticmethod
    def _filter_objects(objects, criteria):
        """
        Filters a list of objects based on specified criteria.

        :param objects: List of objects to be filtered.
        :param criteria: A dictionary where keys are attribute names and values are tuples containing
                         the comparison operator as a string ("==", ">", "<", ">=", "<=") and the value to compare against.
        :return: A list of objects that match all specified attribute values.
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

    def filter_by_type_and_criteria(self, type_to_include, input_list, criteria: dict):
        """
        Filters a list of objects based on specified criteria. Objects must be of type 'type_to_include'

        :param type_to_include: All the returned objects must be of this type.
        :param input_list: List of objects to be filtered.
        :param criteria: A dictionary where keys are attribute names and values are tuples containing
                         the comparison operator as a string ("==", ">", "<", ">=", "<=") and the value to compare against.
        :return: A list of objects of type 'type_to_include' that match all specified attribute values.
        """
        annotations = self.filter_by_type(type_to_include, input_list)
        return self._filter_objects(annotations, criteria)

