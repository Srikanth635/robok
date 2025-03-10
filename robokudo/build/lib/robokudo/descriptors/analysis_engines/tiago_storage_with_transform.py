import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.storage import StorageWriter

import robokudo.descriptors.camera_configs.config_tiago
import robokudo.io.camera_interface
import robokudo.idioms

class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "tiago_storage_with_transform"

    def implementation(self):
        """
        Create a basic pipeline that records perceived sensor data and reads in the transformation data
        """

        tiago_camera_config = robokudo.descriptors.camera_configs.config_tiago.CameraConfig()
        tiago_config = CollectionReaderAnnotator.Descriptor(
            camera_config=tiago_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(tiago_camera_config))

        seq = robokudo.pipeline.Pipeline()
        seq.add_children(
            [
                robokudo.idioms.pipeline_init(),
                CollectionReaderAnnotator(descriptor=tiago_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                StorageWriter(),
            ])
        return seq
