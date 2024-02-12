import copy
from timeit import default_timer

import cv2
import numpy as np
import py_trees
import rospy
import numpy

import open3d as o3d

import robokudo
import robokudo.annotators.core
import robokudo.utils.error_handling
import robokudo.types.annotation
from robokudo.cas import CASViews

from ddynamic_reconfigure_python.ddynamic_reconfigure import DDynamicReconfigure


def on_trackbar(x):
    pass


class ObjectHypothesisVisualizer(robokudo.annotators.core.BaseAnnotator):
    """Show the ObjectHypotheses present in the CAS"""

    def __init__(self, name="ObjectHypothesisVisualizer"):
        super().__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)


    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        start_timer = default_timer()

        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        visualization_img = copy.deepcopy(self.color)

        object_hypotheses = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)
        robokudo.utils.annotator_helper. \
            draw_bounding_boxes_from_object_hypotheses(visualization_img,
                                                       object_hypotheses,
                                                       lambda oh: f"ROI-{oh.id}({len(oh.points.points)})")

        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS

    def send_empty_query_answer(self):
        blackboard = py_trees.Blackboard()
        from robokudo.identifier import BBIdentifier
        import robokudo_msgs.msg
        blackboard.set(BBIdentifier.QUERY_ANSWER, robokudo_msgs.msg.QueryResult())

    def key_callback(self, key):
        if key == ord('1'):
            self.display_mode = self.ViewMode.masked_object
        if key == ord('2'):
            self.display_mode = self.ViewMode.depth_mask
