import copy
import time
import datetime

import numpy as np


class CASViews:
    COLOR_IMAGE = "color_image"
    DEPTH_IMAGE = "depth_image"
    CAM_INFO = "cam_info"
    CLOUD = "cloud"
    CLOUD_ORGANIZED = "cloud_organized"
    TIMESTAMP = "timestamp"
    QUERY = "query"
    VIEWPOINT_CAM_TO_WORLD = "viewpoint_cam_to_world"
    VIEWPOINT_WORLD_TO_CAM = "viewpoint_world_to_cam"

    # TODO this should rather be a plane annotation. We might have multiple planes.
    PLANE = "plane"

class CAS:
    def __init__(self):
        self.timestamp = time.time()
        dt_timestamp = datetime.datetime.fromtimestamp(self.timestamp)
        self.timestamp_readable = dt_timestamp.strftime('%Y-%m-%d %H:%M:%S')
        # self.viewpoint = {} # this should be a VIEW now. see above for VIEWPOINT_*

        # Scene annotations are rather global annotations which are describing the scene.
        # But this would basically only include annotations where you expect multiples of the same type.
        self.scene_annotations = []

        # Identifiables typically hold object candidates that have been detected in the scene
        # and which should further be analysed
        self.identifiables = []

        self.views = {}

    def get(self, view_name: str):
        return self.views[view_name]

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
