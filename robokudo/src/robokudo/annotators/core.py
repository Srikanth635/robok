import logging
import threading
import time
from typing import Optional

import cv2
import numpy as np
import py_trees
import robokudo.pipeline
import robokudo.cas
import robokudo.annotators.outputs
import robokudo.utils.tree
import robokudo.defs

from queue import Queue

"""
This module contains superclasses for annotators.  the two main superclasses are Base- and ThreadedAnnotator.
The first superclass provides convenience methods to access the CAS, 
the tree structure as well as GUI result related functionality.
The threaded annotator provides functionality to call long-running annotators without blocking the main thread.
"""


class BaseAnnotator(py_trees.behaviour.Behaviour):
    class Descriptor:
        class Parameters:
            None

        class Capabilities:
            def __init__(self):
                self.inputs = None
                self.outputs = None

        def __init__(self):
            self.parameters = self.Parameters()
            self.capabilities = self.Capabilities()

    def __init__(self, name="Annotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(BaseAnnotator, self).__init__(name)
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        # self.rk_logger.debug("%s" % (get_line_context(self)))
        self.descriptor = descriptor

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
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

    def key_callback(self, key):
        self.rk_logger.debug("%s.keyCallback() got %i" % (self.__class__.__name__, key))

    def get_cas(self) -> Optional[robokudo.cas.CAS]:
        """
        Get the CAS that is in the parent Robokudo pipeline.
        """
        return self.get_parent_pipeline().cas

    def get_parent_pipeline(self) -> Optional['robokudo.pipeline.Pipeline']:
        """
        Get the pipeline of this annotator
        """
        return robokudo.utils.tree.find_parent_of_type(self, robokudo.pipeline.Pipeline)

    def get_annotator_outputs(self) -> 'robokudo.annotators.outputs.AnnotatorOutputs':
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap))

        pipeline = self.get_parent_pipeline()
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))
        return annotator_outputs

    def get_annotator_output_struct(self) -> 'robokudo.annotators.outputs.AnnotatorOutputStruct':
        return self.get_annotator_outputs().outputs[self.name]


class ThreadedAnnotator(BaseAnnotator):
    def __init__(self, name="ThreadedAnnotator", descriptor=BaseAnnotator.Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(ThreadedAnnotator, self).__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.compute_thread = None
        self.compute_thread_started = None
        self.success_queue = None
        self.feedback_message_queue = None

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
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
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)
        if self.compute_thread.is_alive():
            return py_trees.common.Status.RUNNING
        elif not self.compute_thread_started:
            self.compute_thread.start()
            self.compute_thread_started = True
            return py_trees.common.Status.RUNNING
        # else
        self.compute_thread.join()

        # annotator_outputs = self.get_annotator_outputs()
        # result_image = np.zeros((480, 640, 3), dtype="uint8")
        # result_image[:] = (0, 128, 0)
        #
        # import datetime
        # result_image = cv2.putText(result_image,
        #                            str(datetime.datetime.now()),
        #                            (50, 50),
        #                            cv2.FONT_HERSHEY_SIMPLEX,
        #                            0.5,
        #                            (0, 255, 0),
        #                            2)
        #
        # self.get_annotator_output_struct().set_image(result_image)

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
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s
        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
