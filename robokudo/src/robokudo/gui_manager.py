import copy
import logging
import subprocess
import sys
from typing import Optional

import cv2
import py_trees

import robokudo.pipeline
import robokudo.gui
import robokudo.defs

from robokudo.gui_handler import GUIHandler


# TODO Implement GUI Management so that it works with adding, editing and deleting of Pipelines during runtime


class GUIManager(py_trees.behaviours.Behaviour):

    def __init__(self, name):
        super(GUIManager, self).__init__(name=name)
        # TODO Should this be threadsafe?
        # self.pipelines_to_update = []
        self.pipelines = {}
        self.gui_handlers = {}
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

    def setup(self, timeout):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        self.pipelines = {}
        # The GUIManager should live one level below the top-node (Parallel)
        for node in self.parent.iterate():
            if isinstance(node, robokudo.pipeline.Pipeline):
                self.pipelines[node.name] = node

        # Create GUIhandlers for all pipelines
        # for p in self.pipelines:
        #     if p not in self.gui_handlers:
        #         self.gui_handlers[p] = GUIHandler(p)

        pass

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")

        for pipeline_name in annotator_output_pipeline_map_buffer.map:
            if annotator_output_pipeline_map_buffer.map[pipeline_name].redraw:
                self.rk_logger.debug("%s.update(): Redraw flag on Pipeline %s is true. Copying data"
                                  % (self.__class__.__name__, pipeline_name))

                annotator_output_pipeline_map_visualized.map[pipeline_name] = \
                    copy.deepcopy(annotator_output_pipeline_map_buffer.map[pipeline_name])

                annotator_output_pipeline_map_buffer.map[pipeline_name].redraw = False

        for pipeline_name in annotator_output_pipeline_map_visualized.map:
            assert (pipeline_name in self.pipelines)

            if pipeline_name not in self.gui_handlers:
                self.gui_handlers[pipeline_name] = GUIHandler(self.pipelines[pipeline_name])

        for gui_handler_key in self.gui_handlers:
            self.rk_logger.debug("Call handle on GUI Handler for " + str(gui_handler_key))
            # TODO this should be handled differently! We can't call waitKey properly in different handlers.
            if not self.gui_handlers[gui_handler_key].handle():  # atleast one GUI has received a terminate command
                return py_trees.common.Status.FAILURE

        key = cv2.waitKey(1)

        # print(f"GUI Handler for pipeline {str(self.pipeline.name)}  received key: {key} in window {imshow_title}")

        if key == -1:  # no key pressed. return directly
            return py_trees.common.Status.RUNNING

        # Determine the pipeline that was displayed in the viewer that received the button press
        gui_handler_for_key = self.get_gui_handler_for_detected_key()

        if not gui_handler_for_key:
            raise

        # Key Callback returns false when execution should be stopped.
        if not gui_handler_for_key.handle_keycallback(key):
            return py_trees.common.Status.FAILURE

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """
        This method is called whenever the rest of the RK Behavior Tree has failed.
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
        if new_status is py_trees.Status.INVALID:
            self.rk_logger.debug("It seems like the rest of the tree failed!")
            # Which pipelines should get updated?
            # TODO TRIGGER UPDATE
            # self.trigger_gui_update()

    def get_gui_handler_for_detected_key(self) -> Optional[GUIHandler]:
        # Place a system call to get the title of the window that is currently focussed.
        get_imshow_title = \
            subprocess.run(
                "xprop -id $(xprop -root _NET_ACTIVE_WINDOW | cut -d ' ' -f 5) WM_NAME | awk -F '\"' '{print $2}'",
                capture_output=True, shell=True)
        if get_imshow_title.returncode != 0:
            print(f"GUI Handling can't call system method to get window title: {get_imshow_title.stderr}")
            sys.exit(1)

        imshow_title = get_imshow_title.stdout.strip().decode('utf-8')
        pipeline_name_of_focussed_gui = imshow_title.strip().replace('RoboKudo/', '')
        if pipeline_name_of_focussed_gui not in self.gui_handlers:
            print(f"Couldn't map focus title {pipeline_name_of_focussed_gui} to a GUI Handler")
            return None

        return self.gui_handlers[pipeline_name_of_focussed_gui]



#
# def trigger_gui_update(self, pipeline_to_update : robokudo_bt.pipeline.Pipeline):
#     self.rk_logger.debug("GUI Manager has been notified to update the pipeline  " + pipeline_to_update.name)
#     self.pipelines_to_update.append(pipeline_to_update)
