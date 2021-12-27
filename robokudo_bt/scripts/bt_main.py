#!/usr/bin/env python
import copy
import sys

import cv2
import numpy as np
import py_trees
# import py_trees.console as console
import time
from queue import Queue
import robokudo_bt.cas
from robokudo_bt.cas import CASViews
import robokudo_bt.annotators.core
import robokudo_bt.pipeline
import robokudo_bt.garden
import robokudo_bt.gui
import robokudo_bt.annotators.outputs
import robokudo_bt.annotators.core
import robokudo_bt.annotators.query
import robokudo_bt.io.collection_reader

from timeit import default_timer as timer

import rospy


# todo fix package.xml with proper dependencies
from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.pipeline_trigger import PipelineTrigger


class FakeCollectionReaderAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="FakeCollectionReader"):
        """
        Default construction. Minimal one-time init!
        """
        super(FakeCollectionReaderAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % (self.__class__.__name__))

        self.collection_readers = []
        # self.logger.debug("%s" % (get_line_context(self)))

    def setup(self, timeout):
        self.collection_readers.append(robokudo_bt.io.collection_reader.CollectionReader())
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.logger.debug("%s.initialise()" % (self.__class__.__name__))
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
            cas = robokudo_bt.cas.CAS()
            cas.percepts = [time.time()]
            blackboard.set("CAS", cas)

        else:
            self.feedback_message = "Waiting for incoming sensor data ..."
        self.logger.debug(
            "%s.update()[%s->%s][%s]" % (self.__class__.__name__, self.status, new_status, self.feedback_message))
        return new_status

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


class CaffeAnnotator(robokudo_bt.annotators.core.ThreadedAnnotator):
    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)

        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        vis = copy.deepcopy(self.color)

        # result_image = np.zeros((480, 640, 3), dtype="uint8")
        # result_image[:] = (128, 128, 0)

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

        time.sleep(1)  # in s

        self.logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)
        feedback_message.put("I've had my coffee")
        # result_image = np.zeros((480, 640, 3), dtype="uint8")
        # result_image[:] = (255, 0, 0)
        # blackboard.set("visualizer_image", result_image)


class FailingAnnotator(robokudo_bt.annotators.core.ThreadedAnnotator):
    def __init__(self, name="FailingAnnotator"):
        super(FailingAnnotator, self).__init__(name)
        self.counter = 0

    def initialise(self):
        super(FailingAnnotator, self).initialise()

    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s

        if self.counter == 1:
            success.put(False)
            feedback_message.put("I failed horribly!")
            self.counter = 0
        else:
            self.counter += 1
            self.feedback_message_queue.put("Action successful")
            success.put(True)

        self.logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)


def create_root():
    # root = py_trees.composites.Parallel("RootNodeWithGUI")

    # create second 'pipeline
    second_seq = py_trees.composites.Sequence(name="BS Pipeline")
    second_seq.add_children([
        py_trees.behaviours.Count(name="Annotator A", fail_until=-1, running_until=9, success_until=10),
        py_trees.behaviours.Count(name="Annotator B", fail_until=-1, running_until=9, success_until=10),
        py_trees.behaviours.SuccessEveryN("Repeat Done?", 2)
    ])

    # selector = py_trees.composites.Selector(children=[second_seq])
    # condition = py_trees.decorators.Condition(selector)
    condition = py_trees.decorators.Condition(second_seq)

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

    subseq = py_trees.composites.Sequence("Dummy Sequence")
    subseq.add_child(CaffeAnnotator("CaffeAnnotator"))

    # for annotator in [robokudo_bt.annotators.CollectionReader(), ThreadedAnnotator("ImagePreprocessor"),
    # for annotator in [PipelineTrigger(), robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), FakeCollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"),
    # for annotator in [robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), CollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"),
    for annotator in [
                    robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
                    # robokudo_bt.annotators.query.QueryAnnotator(),
                    CollectionReaderAnnotator(),
                    ImagePreprocessorAnnotator("ImagePreprocessor"),
                    # CaffeAnnotator("CaffeAnnotator"),
                    subseq
                    ]:
                    # robokudo_bt.annotators.query.QueryReply()]:

        # CaffeAnnotator("CaffeAnnotator")]:
        # CaffeAnnotator("CaffeAnnotator"), robokudo_bt.gui.PipelineGUI("RKPipelineGUI")]:
        seq.add_child(annotator)
        # gui_manager.register_annotator(annotator)

    # seq.add_child(robokudo_bt.gui.SetPipelineRedraw())
    # seq.add_child(condition)

    return seq


##############################################################################
# Main
##############################################################################


def main():
    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node('RoboKudo')
    # annotator_outputs = robokudo_bt.AnnotatorOutputs()
    # gui_manager = GUIManager(annotator_outputs)

    # root = create_root(gui_managergui_manager)
    root = robokudo_bt.garden.grow_tree(create_root())

    # mimic the setup_with_descendants available in newer versions
    for child in root.root.children:
        for node in child.iterate():
            node.setup(0)
        root.root.setup(0)

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)
    # blackboard.set("GUIManager", gui_manager)
    # blackboard.set("annotator_outputs", annotator_outputs)
    # blackboard.set("visualizer_image", np.zeros((480, 640, 3), dtype="uint8"))

    rate = rospy.Rate(5)  # in hz
    # for i in range(1, 5000):
    i = 0
    while not rospy.is_shutdown():
        try:
            print("\n--------- Tick {0} ---------\n".format(i))
            assert (isinstance(root, py_trees.BehaviourTree))
            start = timer()
            root.tick()
            end = timer()
            print("Execution took %f seconds \n" % (end - start))
            print("\n")
            py_trees.display.print_ascii_tree(root.root, show_status=True)

            if root.root.children[0].status == py_trees.Status.FAILURE:
                quit()
            i = i + 1
        except KeyboardInterrupt:
            break
        rate.sleep()
    print("\n")


if __name__ == '__main__':
    main()
