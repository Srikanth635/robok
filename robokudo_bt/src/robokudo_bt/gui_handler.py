import cv2
import numpy as np
import open3d as o3d

import py_trees

import robokudo_bt.pipeline
import robokudo_bt.annotators.outputs

class Viewer3D(object):
    def __init__(self):
        app = o3d.visualization.gui.Application.instance
        app.initialize()

        self.main_vis = o3d.visualization.O3DVisualizer("RK 3D Viewer")
        app.add_window(self.main_vis)

    def tick(self):
        app = o3d.visualization.gui.Application.instance
        app.run_one_tick()


class GUIHandler(object):
    """
    A class handling the actual GUI rendering for a given pipeline.
    Will also take care of the callback handling.
    """

    def __init__(self, pipeline : robokudo_bt.pipeline.Pipeline):
        self.pipeline = pipeline
        self.viewer3d = None

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")

        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert(isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))

        # for now we assume that every annotator outputs an image
        self.active_annotator = self.pipeline.get_annotators()[0]
        self.active_annotator_i = 0
        # This variable will cause the update only to happen when the PipelineGUI has notified us
        # This should ensure, that images are primarily update when the pipeline is completed.
        self.update_image_next_time = True

    def handle(self):
        # if self.viewer3d is None:
        #     self.viewer3d = Viewer3D()

        assert (self.active_annotator is not None)
        active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        annotator_list = self.pipeline.get_annotators()

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert(isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))

        if annotator_outputs.redraw:
            annotator_outputs.redraw = False
            self.update_image_next_time = True

        # Check if we have to render something
        if self.update_image_next_time:
            self.update_image_next_time = False
            if annotator_outputs.outputs[active_annotator_instance.name].render_next_time:
            # if annotator_outputs.outputs[active_annotator_instance.name]["renderNextTime"]:
                print("Showing image")
                # img = annotator_outputs.outputs[active_annotator_instance.name]["image"]
                img = annotator_outputs.outputs[active_annotator_instance.name].image
                img_with_annotator_text = cv2.putText(img,
                                                      active_annotator_instance.name,
                                                      (15, 15),
                                                      cv2.FONT_HERSHEY_SIMPLEX,
                                                      0.5,
                                                      (0, 255, 0),
                                                      2)
                cv2.imshow("RoboKudo/" + self.pipeline.name, img_with_annotator_text)
                print("3D Viewer")

        key = cv2.waitKey(1)

        # The 3d viewer has to tick each time to handle all the GUI interactions.
        # TODO handle exit?
        # self.viewer3d.tick()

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

        # TODO properly seperate between different pipelines
        if key == 32: # space
            blackboard = py_trees.blackboard.Blackboard()
            blackboard.set("pipeline_trigger", True)

        # all other keys can be handled by the annotator
        active_annotator_instance.key_callback(key)

        return True
