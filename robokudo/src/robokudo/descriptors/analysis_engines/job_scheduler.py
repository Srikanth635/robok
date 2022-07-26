import py_trees

import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.testing import SlowAnnotator

import robokudo.descriptors.camera_configs.config_kinect_robot

import robokudo.io.camera_interface


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "job_scheduler"

    def implementation(self):
        """
        Create a pipeline which can schedule different perception tasks
        """
        kinect_camera_config = robokudo.descriptors.camera_configs.config_kinect_robot.CameraConfig()
        kinect_config = CollectionReaderAnnotator.Descriptor(
            camera_config=kinect_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(kinect_camera_config))

        seq = robokudo.pipeline.Pipeline("RWPipeline")

        job_scheduling = py_trees.Sequence("Job Scheduling")
        job_scheduling.add_child(robokudo.tree_components.job_scheduler.TogglingJobScheduler())

        # Create the default job with all possible annotators to get a reference in the JobScheduler
        # to all the instances
        job = py_trees.Sequence("Job")
        job.add_children([
            CollectionReaderAnnotator(descriptor=kinect_config),
            ImagePreprocessorAnnotator(),
            SlowAnnotator("Slow1"),
            SlowAnnotator("Slow2"),
            SlowAnnotator("Slow3"),
        ])

        job_scheduling.add_child(job)

        seq.add_children([
            robokudo.annotators.outputs.ClearAnnotatorOutputs(),
            job_scheduling,
        ])

        return seq
