import copy
import time

import cv2
import numpy
import py_trees

import robokudo
import robokudo.types.scene
from robokudo.cas import CASViews
from robokudo.utils.error_handling import catch_and_raise_to_blackboard


class SlowAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    def __init__(self, name="SlowAnnotator", sleep_in_s=1):
        super().__init__(name)
        self.sleep_in_s = sleep_in_s

    """
    A slow Annotator which is just an example of a long-running annotator utilizing the ThreadedAnnotator class.
    """

    def compute(self):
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
        vis = cv2.rectangle(vis, (400, 400), (650, 650), (0, 0, 255), 2)
        self.get_annotator_output_struct().set_image(vis)

        time.sleep(self.sleep_in_s)  # in s

        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)
        self.feedback_message = "SlowAnnotator was successful."

        return py_trees.common.Status.SUCCESS


class EmptyAnnotator(robokudo.annotators.core.BaseAnnotator):
    def __init__(self, name="EmptyAnnotator", sleep_in_s=1):
        super().__init__(name)

    def update(self):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        vis = numpy.zeros((640, 480, 3), dtype="uint8")
        self.get_annotator_output_struct().set_image(vis)

        return py_trees.common.Status.SUCCESS


class FailingAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    """
    A 'caffe' Annotator which is just an example of a long-running annotator utilizing the ThreadedAnnotator class.
    """

    def __init__(self, name="FailingAnnotator"):
        super().__init__(name)
        self.counter = 0

    def initialise(self):
        super().initialise()

    def compute(self):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s

        if self.counter == 1:
            self.feedback_message.put("I failed horribly!")
            self.counter = 0
            return py_trees.Status.FAILURE
        else:
            self.counter += 1
            self.feedback_message_queue.put("Action successful")
            return py_trees.Status.SUCCESS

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
        super().__init__(name)
        self.rk_logger.debug("%s.__init__()" % (self.__class__.__name__))

        self.collection_readers = [self.descriptor]
        # self.rk_logger.debug("%s" % (get_line_context(self)))

    def setup(self, timeout):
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


class ScopedAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Show how analysis scopes are used"""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.analysis_scope = [CASViews.COLOR_IMAGE, CASViews.CLOUD]

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="ScopedAnnotator", descriptor=Descriptor()):
        super().__init__(name, descriptor)

    @catch_and_raise_to_blackboard
    def update(self):
        # self.descriptor.parameters.analysis_scope = [robokudo.types.scene.ObjectHypothesis]  # test overwrite
        # self.descriptor.parameters.analysis_scope = [CASViews.COLOR_IMAGE, CASViews.CLOUD]  # test overwrite
        self.descriptor.parameters.analysis_scope = []  # test overwrite => error case

        data_to_analyze = self.get_data_from_analysis_scope(self.descriptor.parameters.analysis_scope)

        # Your Annotator now has to decide which kinds of data it expects and how it would process them
        if robokudo.types.scene.ObjectHypothesis in data_to_analyze:
            print(f"Annotator is in OH-Analysis mode")
            object_hypotheses = data_to_analyze[robokudo.types.scene.ObjectHypothesis]
            for object_hypothesis in object_hypotheses:
                assert (isinstance(object_hypothesis, robokudo.types.scene.ObjectHypothesis))
                print(f"OH ID: {object_hypothesis.id}")
        else:
            print(f"Annotator is in Scene-Analysis mode")
            cloud = data_to_analyze[CASViews.CLOUD]
            print(f"Cloud points: {len(cloud.points)}")

        return py_trees.common.Status.SUCCESS
