import cv2
import py_trees

import robokudo_bt.pipeline


class GUIHandler(object):
    """
    A class handling the actual GUI rendering for a given pipeline.
    Will also take care of the callback handling.
    """

    def __init__(self, pipeline: robokudo_bt.pipeline.Pipeline):
        self.pipeline = pipeline

        self.active_annotator = self.pipeline.get_annotators()[0]
        self.active_annotator_i = 0
        # This variable will cause the update only to happen when the PipelineGUI has notified us
        # This should ensure, that images are primarily update when the pipeline is completed.
        self.update_image_next_time = True

    def handle(self):
        assert (self.active_annotator is not None)
        active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        annotator_list = self.pipeline.get_annotators()

        # Check if we have to render something
        if self.update_image_next_time:
            self.update_image_next_time = False
            if self.pipeline.annotator_outputs.outputs[active_annotator_instance.name]["renderNextTime"]:
                img = self.pipeline.annotator_outputs.outputs[active_annotator_instance.name]["image"]
                img_with_annotator_text = cv2.putText(img,
                                                      active_annotator_instance.name,
                                                      (15, 15),
                                                      cv2.FONT_HERSHEY_SIMPLEX,
                                                      0.5,
                                                      (0, 255, 0),
                                                      2)
                cv2.imshow("RoboKudo/" + self.pipeline.name, img_with_annotator_text)

        key = cv2.waitKey(1)

        if key == -1:  # no key pressed. return directly
            return True

        print("GUI Handler for pipeline " + str(self.pipeline.name) + " received key: %i" % key)

        if key == 27:  # ESC
            return False

        if key == 81:  # left arrow
            self.active_annotator_i = len(annotator_list) - 1 \
                if self.active_annotator_i == 0 else self.active_annotator_i - 1
            self.active_annotator = annotator_list[self.active_annotator_i]
            self.update_image_next_time = True
            return True

        if key == 83:  # right arrow
            self.active_annotator_i = 0 \
                if self.active_annotator_i == len(annotator_list) - 1 else self.active_annotator_i + 1
            self.active_annotator = annotator_list[self.active_annotator_i]
            self.update_image_next_time = True
            return True

        # all other keys can be handled by the annotator
        active_annotator_instance.keyCallback(key)

        return True
