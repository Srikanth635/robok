#!/usr/bin/env python
import copy
import sys
import random

import cv2
import numpy as np
import py_trees
# import py_trees.console as console
import time
from queue import Queue
import robokudo_bt.cas
from robokudo_bt.annotators.plane import PlaneAnnotator
from robokudo_bt.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo_bt.annotators.testing import SlowAnnotator
from robokudo_bt.cas import CASViews
import robokudo_bt.annotators.core
import robokudo_bt.tree_components
import robokudo_bt.tree_components.better_parallel
import robokudo_bt.pipeline
import robokudo_bt.garden
import robokudo_bt.gui
import robokudo_bt.annotators.outputs
import robokudo_bt.annotators.core
import robokudo_bt.annotators.query
import robokudo_bt.io.collection_reader
from matplotlib import pyplot as plt
from timeit import default_timer as timer

import rospy

# todo fix package.xml with proper dependencies
from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.pipeline_trigger import PipelineTrigger
from robokudo_bt.annotators.pointcloud_crop import PointcloudCropAnnotator
from robokudo_bt.identifier import BBIdentifier


def rk_trees_simple():
    """
    Create a pipeline with a nested belief state pipeline
    """
    #
    image_preprocessor_config = ImagePreprocessorAnnotator.Descriptor()
    image_preprocessor_config.parameters.depth_trunc = 4.5

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")
    seq.add_children(
        [
            robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor", descriptor=image_preprocessor_config),
            SlowAnnotator("SlowAnnotator"),
        ])
    # seq.add_child(annotator)

    return seq


def rk_trees_simple_with_crop():
    """
    Create a pipeline with a nested belief state pipeline
    """

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")
    seq.add_children(
        [
            # PipelineTrigger(),
            robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            PointcloudCropAnnotator(),
            PlaneAnnotator(),
            PointCloudClusterExtractor(),
            # SlowAnnotator("SlowAnnotator",sleep_in_s=0),
        ])
    # seq.add_child(annotator)

    return seq


def rk_trees_bs():
    """
    Create a pipeline with a nested belief state pipeline
    """

    # create second 'pipeline
    second_seq = py_trees.composites.Sequence(name="BS Pipeline")
    second_seq.add_children([
        py_trees.behaviours.Count(name="Annotator A", fail_until=-1, running_until=9, success_until=10),
        py_trees.behaviours.Count(name="Annotator B", fail_until=-1, running_until=9, success_until=10),
        py_trees.behaviours.SuccessEveryN("Repeat Done?", 2)
    ])
    condition = py_trees.decorators.Condition(second_seq)

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

    for annotator in [
        robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
        CollectionReaderAnnotator(),
        ImagePreprocessorAnnotator("ImagePreprocessor"),
        SlowAnnotator("SlowAnnotator"),
    ]:
        seq.add_child(annotator)

    seq.add_child(robokudo_bt.gui.SetPipelineRedraw())
    seq.add_child(condition)

    return seq


def rk_trees_pipeline_trigger():
    """
    Create a pipeline which includes a pipeline trigger. This will make the pipeline
    wait until a trigger (keypress) gets detected.
    """

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

    for annotator in [
        PipelineTrigger(),
        robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
        CollectionReaderAnnotator(),
        ImagePreprocessorAnnotator("ImagePreprocessor"),
        SlowAnnotator("SlowAnnotator"),
    ]:
        seq.add_child(annotator)

    return seq


def rk_trees_pipeline_queries():
    """
    Create a pipeline which responds to a query
    """

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

    for annotator in [
        robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo_bt.annotators.query.QueryAnnotator(),
        CollectionReaderAnnotator(),
        ImagePreprocessorAnnotator("ImagePreprocessor"),
        SlowAnnotator("SlowAnnotator"),
        robokudo_bt.annotators.query.QueryReply(),
    ]:
        seq.add_child(annotator)

    return seq


def rk_trees_pipeline_job_scheduler():
    """
    Create a pipeline which can schedule different perception tasks
    """

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

    job_scheduling = py_trees.Sequence("Job Scheduling")
    job_scheduling.add_child(robokudo_bt.tree_components.job_scheduler.TogglingJobScheduler())

    # Create the default job with all possible annotators to get a reference in the JobScheduler
    # to all the instances
    job = py_trees.Sequence("Job")
    job.add_children([
        CollectionReaderAnnotator(),
        ImagePreprocessorAnnotator(),
        SlowAnnotator("Slow1"),
        SlowAnnotator("Slow2"),
        SlowAnnotator("Slow3"),
    ])

    job_scheduling.add_child(job)

    seq.add_children([
        robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
        job_scheduling,
    ])

    return seq


def rk_trees_parallel_in_pipeline():
    """
    Create a pipeline two parallel annotators
    """

    seq = robokudo_bt.pipeline.Pipeline("RWPipeline")
    # parallel = py_trees.composites.Parallel()
    parallel = robokudo_bt.tree_components.better_parallel.Parallel(
        policy=robokudo_bt.tree_components.better_parallel.ParallelPolicy.SuccessOnAll(synchronise=True))
    parallel.add_children(
        [
            # py_trees.behaviours.Count(name="Annotator A", fail_until=-1, running_until=30, success_until=1000),
            # py_trees.behaviours.Count(name="Annotator B", fail_until=-1, running_until=15, success_until=1000)
            SlowAnnotator("Slow1Annotator", sleep_in_s=4),
            SlowAnnotator("Slow2Annotator", sleep_in_s=2)
        ]
    )

    for annotator in [
        PipelineTrigger(),
        robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
        CollectionReaderAnnotator(),
        ImagePreprocessorAnnotator("ImagePreprocessor"),
        SlowAnnotator("FastAnnotator", sleep_in_s=1),
        parallel,
        SlowAnnotator("Slow3Annotator", sleep_in_s=2),
    ]:
        seq.add_child(annotator)

    return seq


def create_root():
    # return rk_trees_pipeline_job_scheduler()
    # return rk_trees_bs()
    # return rk_trees_parallel_in_pipeline()
    # return rk_trees_simple()
    return rk_trees_simple_with_crop()
    # return rk_trees_pipeline_queries()

    # seq = robokudo_bt.pipeline.Pipeline("RWPipeline")
    #
    # subseq = py_trees.composites.Sequence("Dummy Sequence")
    # subseq.add_child(SlowAnnotator("SlowAnnotator"))
    #
    # # for annotator in [robokudo_bt.annotators.CollectionReader(), ThreadedAnnotator("ImagePreprocessor"),
    # # for annotator in [PipelineTrigger(), robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), FakeCollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"),
    # # for annotator in [robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(), CollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"),
    # for annotator in [
    #     robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
    #     # robokudo_bt.annotators.query.QueryAnnotator(),
    #     CollectionReaderAnnotator(),
    #     ImagePreprocessorAnnotator("ImagePreprocessor"),
    #     # SlowAnnotator("SlowAnnotator"),
    #     subseq
    # ]:
    #     # robokudo_bt.annotators.query.QueryReply()]:
    #
    #     # SlowAnnotator("SlowAnnotator")]:
    #     # SlowAnnotator("SlowAnnotator"), robokudo_bt.gui.PipelineGUI("RKPipelineGUI")]:
    #     seq.add_child(annotator)
    #     # gui_manager.register_annotator(annotator)
    #
    # # seq.add_child(robokudo_bt.gui.SetPipelineRedraw())
    # # seq.add_child(condition)
    #
    # return seq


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
            # py_trees.display.print_ascii_tree(root.root, show_status=True)

            if root.root.children[0].status == py_trees.Status.FAILURE:
                rospy.signal_shutdown("GUI exit called.")

            i = i + 1

        except KeyboardInterrupt:
            break
        rate.sleep()
    print("\n")


if __name__ == '__main__':
    main()
