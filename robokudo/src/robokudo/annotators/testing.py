import copy
import time
from queue import Queue

import cv2
import py_trees

import robokudo
from robokudo.cas import CASViews


class SlowAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    def __init__(self, name="SlowAnnotator", sleep_in_s=1):
        super(SlowAnnotator, self).__init__(name)
        self.sleep_in_s = sleep_in_s

    """
    A slow Annotator which is just an example of a long-running annotator utilizing the ThreadedAnnotator class.
    """
    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)

        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        vis = copy.deepcopy(self.color)

        import datetime
        vis = cv2.putText(vis,
                          str(datetime.datetime.now()),
                          (50, 50),
                          cv2.FONT_HERSHEY_SIMPLEX,
                          0.5,
                          (0, 255, 0),
                          2)
        vis = cv2.rectangle(vis, (400,400), (650, 650), (0, 0, 255), 2)
        self.get_annotator_output_struct().set_image(vis)

        time.sleep(self.sleep_in_s)  # in s

        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)
        feedback_message.put("SlowAnnotator was successful.")


class FailingAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    """
    A 'caffe' Annotator which is just an example of a long-running annotator utilizing the ThreadedAnnotator class.
    """
    def __init__(self, name="FailingAnnotator"):
        super(FailingAnnotator, self).__init__(name)
        self.counter = 0

    def initialise(self):
        super(FailingAnnotator, self).initialise()

    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s

        if self.counter == 1:
            success.put(False)
            feedback_message.put("I failed horribly!")
            self.counter = 0
        else:
            self.counter += 1
            self.feedback_message_queue.put("Action successful")
            success.put(True)

        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)


class FakeCollectionReaderAnnotator(robokudo.annotators.core.BaseAnnotator):
    """
    A collection reader that just waits for a couple of iterations until it lets go and the rest
    of the pipeline can continue.
    """
    def __init__(self, name="FakeCollectionReader"):
        """
        Default construction. Minimal one-time init!
        """
        super(FakeCollectionReaderAnnotator, self).__init__(name)
        self.rk_logger.debug("%s.__init__()" % (self.__class__.__name__))

        self.collection_readers = []
        # self.rk_logger.debug("%s" % (get_line_context(self)))

    def setup(self, timeout):
        self.collection_readers.append(robokudo.io.collection_reader.CollectionReader())
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % (self.__class__.__name__))
        self.counter = 0

        # Clear all feedback messages when Collection Reader starts over
        assert (isinstance(self.parent, py_trees.composites.Sequence))
        for child in self.parent.children:
            child.feedback_message = ''

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.counter += 1
        new_status = py_trees.common.Status.SUCCESS if self.counter == 3 else py_trees.common.Status.RUNNING
        if new_status == py_trees.common.Status.SUCCESS:
            self.feedback_message = "Got sensor data!"
            # Create a new CAS
            blackboard = py_trees.Blackboard()
            cas = robokudo.cas.CAS()
            cas.percepts = [time.time()]
            blackboard.set("CAS", cas)

        else:
            self.feedback_message = "Waiting for incoming sensor data ..."
        self.rk_logger.debug(
            "%s.update()[%s->%s][%s]" % (self.__class__.__name__, self.status, new_status, self.feedback_message))
        return new_status

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


