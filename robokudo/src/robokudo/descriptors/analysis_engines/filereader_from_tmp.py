import robokudo.analysis_engine
from robokudo.annotators.camera_viewpoint_visualizer import CameraViewpointVisualizer

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator

import robokudo.descriptors.camera_configs.config_filereader_playback

import robokudo.io.file_reader_interface
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "filereader_from_tmp"

    def implementation(self):
        """
        Basic demo to read from the local filesystem into RK
        """
        cr_fr_camera_config = robokudo.descriptors.camera_configs.config_filereader_playback.CameraConfig()
        cr_fr_camera_config.loop = True
        cr_fr_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_fr_camera_config,
            camera_interface=robokudo.io.file_reader_interface.FileReaderInterface(cr_fr_camera_config))

        seq = robokudo.pipeline.Pipeline("FileReaderPipeline")
        seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=cr_fr_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(),
                #PlaneAnnotator(),
                #PointCloudClusterExtractor(),
            ])
        return seq
