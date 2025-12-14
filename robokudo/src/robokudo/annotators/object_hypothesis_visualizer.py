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
import robokudo_msgs.msg
from robokudo.cas import CASViews


class ObjectHypothesisVisualizer(robokudo.annotators.core.BaseAnnotator):
    """Show the ObjectHypotheses present in the CAS"""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                # If set to true, only visualize an Object that matches the 'object.type' from the Query
                self.query_aware = True

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="ObjectHypothesisVisualizer", descriptor=Descriptor()):
        super().__init__(name, descriptor)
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
        visualized_geometries = []

        if self.descriptor.parameters.query_aware:
            query = None  # type: robokudo_msgs.msg.QueryGoal
            if self.get_cas().contains(CASViews.QUERY):
                query = self.get_cas().get(CASViews.QUERY)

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

            if self.descriptor.parameters.query_aware and query is not None and query.obj.type != "":
                matching_object_hypotheses = []
                for oh in object_hypotheses:
                    classifications = self.get_cas().filter_by_type_and_criteria(
                        robokudo.types.annotation.Classification,
                        oh.annotations,
                        criteria={"classname": ("==", f"{query.obj.type}")})

                    if len(classifications) > 0:
                        matching_object_hypotheses.append(oh)

                robokudo.utils.annotator_helper. \
                    draw_bounding_boxes_from_object_hypotheses(visualization_img,
                                                               matching_object_hypotheses,
                                                               get_box_text)


            else:
                robokudo.utils.annotator_helper. \
                    draw_bounding_boxes_from_object_hypotheses(visualization_img,
                                                               object_hypotheses,
                                                               get_box_text)
        for object_hypothesis in object_hypotheses:
            visualized_geometries.append(object_hypothesis.points)

        self.get_annotator_output_struct().set_image(visualization_img)
        self.get_annotator_output_struct().set_geometries(visualized_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS
