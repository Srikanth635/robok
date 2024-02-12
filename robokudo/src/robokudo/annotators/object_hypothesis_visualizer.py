import copy
from timeit import default_timer

import py_trees

import robokudo
import robokudo.annotators.core
import robokudo.utils.error_handling
import robokudo.types.annotation
from robokudo.cas import CASViews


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
