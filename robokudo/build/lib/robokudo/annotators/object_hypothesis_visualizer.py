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
from robokudo.cas import CASViews


class ObjectHypothesisVisualizer(robokudo.annotators.core.BaseAnnotator):
    """Show the ObjectHypotheses present in the CAS"""

    def __init__(self, name="ObjectHypothesisVisualizer"):
        super().__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def draw_text_middle(self, image, text, color=(0, 0, 255), font=cv2.FONT_HERSHEY_SIMPLEX, font_scale=1,
                         thickness=2):
        # Get the size of the text
        text_size = cv2.getTextSize(text, font, font_scale, thickness)[0]

        # Calculate the position to place the text in the middle
        text_x = (image.shape[1] - text_size[0]) // 2
        text_y = (image.shape[0] + text_size[1]) // 2

        # Draw the text on the image
        cv2.putText(image, text, (text_x, text_y), font, font_scale, color, thickness)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        start_timer = default_timer()

        visualization_img = self.get_cas().get_copy(CASViews.COLOR_IMAGE)

        object_hypotheses = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)
        if len(object_hypotheses) == 0:
            self.draw_text_middle(visualization_img, "No Object Hypotheses")
        else:
            def get_box_text(oh):
                max_conf = -1
                best_classification = None

                for oh_anno in oh.annotations:
                    if isinstance(oh_anno, robokudo.types.annotation.Classification):
                        if oh_anno.confidence > max_conf:
                            max_conf = oh_anno.confidence
                            best_classification = oh_anno

                if best_classification is None:
                    return f"ROI-{oh.id}"
                else:
                    return f"{oh.id}: {best_classification.classname}, {best_classification.confidence:.2f}"

            robokudo.utils.annotator_helper. \
                draw_bounding_boxes_from_object_hypotheses(visualization_img,
                                                           object_hypotheses,
                                                           get_box_text)

        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS
