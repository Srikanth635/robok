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


# todo fix package.xml with proper dependencies


class CollectionReader(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="CollectionReader"):
        """
        Default construction. Minimal one-time init!
        """
        super(CollectionReader, self).__init__(name)
        self.logger.debug("%s.__init__()" % (self.__class__.__name__))
        # self.logger.debug("%s" % (get_line_context(self)))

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


class ThreadedAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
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

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert(isinstance(annotator_output_pipeline_map_buffer,
                          robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap))

        # TODO This should maybe be a method in BaseAnnotator
        pipeline = self.parent
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))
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

        annotator_outputs.outputs[self.name]["image"] = result_image
        annotator_outputs.outputs[self.name]["renderNextTime"] = True

        # Read return value from the compute method
        assert (isinstance(self.success_queue, Queue))
        assert (isinstance(self.feedback_message_queue, Queue))

        if not self.feedback_message_queue.empty():
            self.feedback_message = self.feedback_message_queue.get()

        # success if no failure is set
        if self.success_queue.empty():
            return py_trees.common.Status.SUCCESS

        if self.success_queue.get() == False:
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


class CaffeAnnotator(ThreadedAnnotator):
    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        # Get data from CAS:
        blackboard = py_trees.Blackboard()

        cas = blackboard.get("CAS")
        assert (isinstance(cas, robokudo_bt.cas.CAS))
        self.logger.debug("I'm working with the CAS created at %s" % cas.timestamp_readable)

        time.sleep(1)  # in s

        self.logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)
        feedback_message.put("I've had my coffee")
        # result_image = np.zeros((480, 640, 3), dtype="uint8")
        # result_image[:] = (255, 0, 0)
        # blackboard.set("visualizer_image", result_image)


class FailingAnnotator(ThreadedAnnotator):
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
    for annotator in [CollectionReader(), FailingAnnotator("FailingAnnotator"),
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


# TODO Rewrite the GUI manager as a behavior?
# Could simply be run in Parallel with a Sequence containing Annotators.
# This will easily allow to scale the amount of pipelines with their own GUIs.
# class GUIManager:
#     def __init__(self, annotator_outputs):
#         self.active_annotator = None
#         self.active_annotator_i = None
#         self.drawing_annotators = []
#         self.annotator_outputs = annotator_outputs
#         # self.first_run = True
#
#     """
#     Return false if program should be terminated
#     """
#
#     def handle(self):
#         assert (self.active_annotator is not None)
#
#         # blackboard = py_trees.blackboard.Blackboard()
#         # img = blackboard.get("visualizer_image")
#
#         active_annotator_instance = self.active_annotator  # type: BaseAnnotator
#
#         # Check if we have to render something
#         if self.annotator_outputs.outputs[active_annotator_instance.name]["renderNextTime"]:
#             img = self.annotator_outputs.outputs[active_annotator_instance.name]["image"]
#             img_with_annotator_text = cv2.putText(img,
#                                                   active_annotator_instance.name,
#                                                   (15, 15),
#                                                   cv2.FONT_HERSHEY_SIMPLEX,
#                                                   0.5,
#                                                   (0, 255, 0),
#                                                   2)
#             cv2.imshow("RoboKudo", img_with_annotator_text)
#
#         key = cv2.waitKey(1)
#
#         if key == -1:  # no key pressed. return directly
#             return True
#
#         print("GUI Manager received key: %i" % key)
#
#         if key == 27:  # ESC
#             return False
#
#         if key == 81:  # left arrow
#             self.active_annotator_i = len(self.drawing_annotators) - 1 \
#                 if self.active_annotator_i == 0 else self.active_annotator_i - 1
#             self.active_annotator = self.drawing_annotators[self.active_annotator_i]
#             return True
#
#         if key == 83:  # right arrow
#             self.active_annotator_i = 0 \
#                 if self.active_annotator_i == len(self.drawing_annotators) - 1 else self.active_annotator_i + 1
#             self.active_annotator = self.drawing_annotators[self.active_annotator_i]
#             return True
#
#         # all other keys can be handled by the annotator
#         active_annotator_instance.keyCallback(key)
#
#         return True
#
#     # For now we make the assumption that annotators are not destroyed or added during runtime
#     # Annotator is a Annotator instance
#     def register_annotator(self, annotator):
#         self.drawing_annotators.append(annotator)
#         self.annotator_outputs.init_annotator(annotator.name)
#
#         if self.active_annotator is None:
#             self.active_annotator = annotator
#             self.active_annotator_i = 0


# class AnnotatorOutputs:
#     def __init__(self):
#         self.outputs = {}  # key : Annotatorname, value: {'image' = x ,'cloud' =  y, 'lock' = RLock? , 'renderNextTime' = True/False}
#
#     def init_annotator(self, annotator_name):
#         self.outputs[annotator_name] = {
#             "image": np.zeros((640, 480, 3), dtype="uint8"),
#             "cloud": None,
#             "lock": None,
#             "renderNextTime": True  # render defaults on first run
#         }
#


def main():
    py_trees.logging.level = py_trees.logging.Level.DEBUG

    # annotator_outputs = robokudo_bt.AnnotatorOutputs()
    # gui_manager = GUIManager(annotator_outputs)

    # root = create_root(gui_managergui_manager)
    root = robokudo_bt.garden.grow_tree(create_root())
    # root.setup(0)

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)
    # blackboard.set("GUIManager", gui_manager)
    # blackboard.set("annotator_outputs", annotator_outputs)
    blackboard.set("visualizer_image", np.zeros((480, 640, 3), dtype="uint8"))

    for i in range(1, 5000):
        try:
            print("\n--------- Tick {0} ---------\n".format(i))
            assert (isinstance(root, py_trees.BehaviourTree))
            root.tick()
            print("\n")
            # print(py_trees.display.ascii_tree(root, ))
            py_trees.display.print_ascii_tree(root.root, show_status=True)

            # print(py_trees.display.unicode_tree(root=root, show_status=True))
            # TODO Cancel Execution when GUI is escaped
            if root.root.children[0].status == py_trees.Status.FAILURE:
                return

            time.sleep(0.2)
        except KeyboardInterrupt:
            break
    print("\n")


if __name__ == '__main__':
    main()
