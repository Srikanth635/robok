import py_trees

import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.testing import SlowAnnotator

import robokudo.descriptors.camera_configs.config_kinect_robot

import robokudo.io.camera_interface


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "nested_pipeline"

    def implementation(self):
        """
        Create a pipeline with a nested belief state pipeline
        """
        kinect_camera_config = robokudo.descriptors.camera_configs.config_kinect_robot.CameraConfig()
        kinect_config = CollectionReaderAnnotator.Descriptor(
            camera_config=kinect_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(kinect_camera_config))

        # create second 'pipeline
        second_seq = py_trees.composites.Sequence(name="BS Pipeline")
        second_seq.add_children([
            py_trees.behaviours.Count(name="Annotator A", fail_until=-1, running_until=9, success_until=10),
            py_trees.behaviours.Count(name="Annotator B", fail_until=-1, running_until=9, success_until=10),
            py_trees.behaviours.SuccessEveryN("Repeat Done?", 2)
        ])
        condition = py_trees.decorators.Condition(second_seq)

        seq = robokudo.pipeline.Pipeline("RWPipeline")

        for annotator in [
            robokudo.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(descriptor=kinect_config),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("SlowAnnotator"),
        ]:
            seq.add_child(annotator)

        seq.add_child(robokudo.gui.SetPipelineRedraw())
        seq.add_child(condition)

        return seq
