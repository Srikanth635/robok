import py_trees

import robokudo_bt.pipeline
import robokudo_bt.gui
from robokudo_bt.gui_handler import GUIHandler


# TODO Implement GUI Management so that it works with adding, editing and deleting of Pipelines during runtime


class GUIManager(py_trees.behaviours.Behaviour):

    def __init__(self, name):
        super(GUIManager, self).__init__(name=name)
        # TODO Should this be threadsafe?
        self.pipelines_to_update = []
        self.pipelines = []
        self.gui_handlers = {}

    def setup(self, timeout):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

        # Collect all PipelineGUI Behaviors.
        pipeline_guis = []
        # The GUIManager should live one level below the top-node (Parallel)
        for node in self.parent.iterate():
            if isinstance(node, robokudo_bt.gui.PipelineGUI):
                pipeline_guis.append(node)

        self.pipelines = [pipeline_gui.parent for pipeline_gui in pipeline_guis]

        # Create GUIhandlers for all pipelines
        for p in self.pipelines:
            if p not in self.gui_handlers:
                self.gui_handlers[p] = GUIHandler(p)

        pass

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.logger.debug("%s.update()" % self.__class__.__name__)

        # Notify GUI Handlers if update triggers came in
        while self.pipelines_to_update:
            pipeline_to_update = self.pipelines_to_update.pop(0)
            assert(isinstance(pipeline_to_update, robokudo_bt.pipeline.Pipeline))
            gui_handler_for_pipeline = self.gui_handlers[pipeline_to_update]
            assert(isinstance(gui_handler_for_pipeline, GUIHandler))
            gui_handler_for_pipeline.update_image_next_time = True

        for gui_handler_key in self.gui_handlers:
            self.logger.debug("Call handle on GUI Handler for " + str(gui_handler_key.name))
            if not self.gui_handlers[gui_handler_key].handle(): # atleast one GUI has received a terminate command
                return py_trees.common.Status.FAILURE

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """
        This method is called whenever the rest of the RK Behavior Tree has failed.
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
        if new_status is py_trees.Status.INVALID:
            self.logger.debug("It seems like the rest of the tree failed!")

    def trigger_gui_update(self, pipeline_to_update : robokudo_bt.pipeline.Pipeline):
        self.logger.debug("GUI Manager has been notified to update the pipeline  " + pipeline_to_update.name)
        self.pipelines_to_update.append(pipeline_to_update)