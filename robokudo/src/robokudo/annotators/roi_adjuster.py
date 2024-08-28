import copy
from timeit import default_timer

import cv2
import py_trees

import robokudo
import robokudo.annotators.core
import robokudo.utils.error_handling
import robokudo.types.annotation
import robokudo.types.scene
import robokudo.utils.annotator_helper
import robokudo.utils.cv_helper
import robokudo_msgs.msg
from robokudo.cas import CASViews


class ROIAdjusterAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Grow or shrink ROIs on Object Hypotheses"""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.offset_pixel = 20  # in pixels to be added to either side of the ROI. Can be negative or positive.
                self.analysis_scope = robokudo.types.scene.ObjectHypothesis
                # This is the value that will be added to an associated mask if the ROI is grown
                self.fill_value_mask = 0

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="ROIAdjusterAnnotator", descriptor=Descriptor()):
        super().__init__(name, descriptor)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        start_timer = default_timer()
        color = self.get_cas().get(CASViews.COLOR_IMAGE)

        object_hypotheses = self.get_cas().filter_annotations_by_type(self.descriptor.parameters.analysis_scope)
        for object_hypothesis in object_hypotheses:
            robokudo.utils.cv_helper.adjust_image_roi(color, object_hypothesis.roi,
                                                      self.descriptor.parameters.offset_pixel)

            if object_hypothesis.roi.mask is not None:
                object_hypothesis.roi.mask = \
                    robokudo.utils.cv_helper.adjust_mask(object_hypothesis.roi.mask,
                                                         self.descriptor.parameters.offset_pixel,
                                                         fill_value=self.descriptor.parameters.fill_value_mask)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
