#!/usr/bin/env python
import asyncio
import datetime
from concurrent.futures import ThreadPoolExecutor
from functools import wraps

import numpy as np
import py_trees
# import py_trees.console as console
import time
import threading
import cv2
from queue import Queue
import robokudo_bt.cas
import robokudo_bt.annotators.core
import robokudo_bt.pipeline
import robokudo_bt.garden
import robokudo_bt.annotators.outputs
import robokudo_bt.annotators.core
import robokudo_bt.io.collection_reader

from timeit import default_timer as timer

import rospy

# todo fix package.xml with proper dependencies

class PipelineTrigger(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="PipelineTrigger"):
        super(PipelineTrigger, self).__init__(name)

    def update(self):
        self.logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.blackboard.Blackboard()
        pipeline_trigger = blackboard.get("pipeline_trigger")

        if pipeline_trigger:
            blackboard.set("pipeline_trigger", False)
            return py_trees.Status.SUCCESS

        return py_trees.Status.RUNNING

class ImagePreprocessorAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="ImagePreprocessor"):
        """
        Default construction. Minimal one-time init!
        """
        super(ImagePreprocessorAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % (self.__class__.__name__))
        self.color = None

    def update(self):
        self.color = self.get_cas().get("color_image")

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert(isinstance(annotator_output_pipeline_map_buffer,
                          robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap))

        pipeline = self.get_parent_pipeline()
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))

        annotator_outputs.outputs[self.name]["image"] = self.color
        annotator_outputs.outputs[self.name]["renderNextTime"] = True

        return py_trees.Status.SUCCESS

class CollectionReaderAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="CollectionReader"):
        """
        Default construction. Minimal one-time init!
        """
        super(CollectionReaderAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % (self.__class__.__name__))

        self.collection_readers = []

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

        # TODO check against proper config
        if len(self.collection_readers) == 0:
            self.collection_readers.append(robokudo_bt.io.collection_reader.CollectionReader())

            for collection_reader in self.collection_readers:
                collection_reader.init()


    def update(self):
        """
        Called every time the behavior is ticked.
        """
        # self.feedback_message = "Got sensor data!"
        # # Create a new CAS
        # blackboard = py_trees.Blackboard()
        # cas = robokudo_bt.cas.CAS()
        # cas.percepts = [time.time()]
        # blackboard.set("CAS", cas)

        all_crs_have_data = True
        for collection_reader in self.collection_readers:
            all_crs_have_data = all_crs_have_data & collection_reader.camera_interface.has_new_data()

        if all_crs_have_data:
            self.logger.debug( "%s.update(): All CRs have new data! Creating a new CAS." % (self.__class__.__name__))
            pipeline = self.get_parent_pipeline()
            pipeline.create_new_cas()

            for collection_reader in self.collection_readers:
                collection_reader.camera_interface.set_data(self.get_cas())

            self.feedback_message = "Got sensor data..."
            return py_trees.Status.SUCCESS
        else:
            self.feedback_message = "Waiting for incoming sensor data ..."
            return py_trees.Status.RUNNING

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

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
        # Get data from CAS:
        # blackboard = py_trees.Blackboard()
        #
        # cas = blackboard.get("CAS")
        # assert (isinstance(cas, robokudo_bt.cas.CAS))
        # self.logger.debug("I'm working with the CAS created at %s" % cas.timestamp_readable)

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

    seq = robokudo_bt.pipeline.Pipeline("RKPipeline")

    # for annotator in [CollectionReader(), ThreadedAnnotator("ImagePreprocessor"), CaffeAnnotator("CaffeAnnotator")]:
    # for annotator in [PipelineTrigger(), robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), CollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"),
    # for annotator in [robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), CollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"),
    for annotator in [robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), CollectionReaderAnnotator(), ImagePreprocessorAnnotator("ImagePreprocessor"),
                      CaffeAnnotator("CaffeAnnotator")]:
        # CaffeAnnotator("CaffeAnnotator"), robokudo_bt.gui.PipelineGUI("RKPipelineGUI")]:
        seq.add_child(annotator)
        # gui_manager.register_annotator(annotator)

    # root.add_child(GUIBehaviorManager("GUIBehaviorManager"))
    # root.add_child(seq)

    return seq


##############################################################################
# Main
##############################################################################



def main():
    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node('RoboKudo', anonymous=True)
    # annotator_outputs = robokudo_bt.AnnotatorOutputs()
    # gui_manager = GUIManager(annotator_outputs)

    # root = create_root(gui_managergui_manager)
    root = robokudo_bt.garden.grow_tree(create_root())
    # root.setup(0)

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)
    # blackboard.set("GUIManager", gui_manager)
    # blackboard.set("annotator_outputs", annotator_outputs)
    # blackboard.set("visualizer_image", np.zeros((480, 640, 3), dtype="uint8"))

    rate = rospy.Rate(5) # in hz
    for i in range(1, 5000):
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
                return

            rate.sleep()
        except KeyboardInterrupt:
            break
    print("\n")


if __name__ == '__main__':
    main()
