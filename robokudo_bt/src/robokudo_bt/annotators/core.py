import threading
import time
from typing import Optional

import cv2
import numpy as np
import py_trees
import robokudo_bt.pipeline
import robokudo_bt.cas
import robokudo_bt.annotators.outputs

from queue import Queue


class BaseAnnotator(py_trees.behaviour.Behaviour):
    def __init__(self, name="Annotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(BaseAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        # self.logger.debug("%s" % (get_line_context(self)))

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

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

    def key_callback(self, key):
        self.logger.debug("%s.keyCallback() got %i" % (self.__class__.__name__, key))

    def get_cas(self) -> Optional[robokudo_bt.cas.CAS]:
        """
        Get the CAS that is in the parent Robokudo pipeline.
        """
        current_parent = self.parent
        while current_parent is not None:
            if type(current_parent) == robokudo_bt.pipeline.Pipeline:
                self.logger.debug("found pipeline parent")
                return current_parent.cas
            else:
                current_parent = self.parent.parent
        return None

    def get_parent_pipeline(self) -> Optional[robokudo_bt.pipeline.Pipeline]:
        """
        Get the pipeline of this annotator
        """
        current_parent = self.parent
        while current_parent is not None:
            if type(current_parent) == robokudo_bt.pipeline.Pipeline:
                self.logger.debug("found pipeline parent")
                return current_parent
            else:
                current_parent = self.parent.parent
        return None

    def get_annotator_outputs(self) -> robokudo_bt.annotators.outputs.AnnotatorOutputs:
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap))

        pipeline = self.get_parent_pipeline()
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))
        return annotator_outputs

    def get_annotator_output_struct(self) -> robokudo_bt.annotators.outputs.AnnotatorOutputStruct:
        return self.get_annotator_outputs().outputs[self.name]


class ThreadedAnnotator(BaseAnnotator):
    def __init__(self, name="ThreadedAnnotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(ThreadedAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.compute_thread = None
        self.compute_thread_started = None
        self.success_queue = None
        self.feedback_message_queue = None

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        self.success_queue = Queue()
        self.feedback_message_queue = Queue()
        self.compute_thread = threading.Thread(target=self.compute,
                                               args=(self.success_queue, self.feedback_message_queue))
        self.compute_thread_started = False
        self.feedback_message = ""

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.logger.debug("%s.update()" % self.__class__.__name__)
        if self.compute_thread.is_alive():
            return py_trees.common.Status.RUNNING
        elif not self.compute_thread_started:
            self.compute_thread.start()
            self.compute_thread_started = True
            return py_trees.common.Status.RUNNING
        # else
        self.compute_thread.join()

        # annotator_outputs = self.get_annotator_outputs()
        result_image = np.zeros((480, 640, 3), dtype="uint8")
        result_image[:] = (0, 128, 0)

        import datetime
        result_image = cv2.putText(result_image,
                                   str(datetime.datetime.now()),
                                   (50, 50),
                                   cv2.FONT_HERSHEY_SIMPLEX,
                                   0.5,
                                   (0, 255, 0),
                                   2)

        # annotator_outputs.outputs[self.name]["image"] = result_image
        # annotator_outputs.outputs[self.name]["renderNextTime"] = True
        # annotator_outputs.outputs[self.name].set_image(result_image)
        self.get_annotator_output_struct().set_image(result_image)

        # Read return value from the compute method
        assert (isinstance(self.success_queue, Queue))
        assert (isinstance(self.feedback_message_queue, Queue))

        if not self.feedback_message_queue.empty():
            self.feedback_message = self.feedback_message_queue.get()

        # success if no failure is set
        if self.success_queue.empty():
            return py_trees.common.Status.SUCCESS

        if not self.success_queue.get():
            return py_trees.common.Status.FAILURE

        return py_trees.common.Status.SUCCESS

    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s
        self.logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
