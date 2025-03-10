import robokudo.analysis_engine
from robokudo.annotators.camera_viewpoint_visualizer import CameraViewpointVisualizer

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator

import robokudo.descriptors.camera_configs.config_filereader_playback

import robokudo.io.file_reader_interface
from robokudo.annotators.pipeline_trigger import PipelineTrigger
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "filereader_from_tmp"

    def implementation(self):
        """
        Basic demo to read sensory data from the local filesystem into RK.
        Please clone https://gitlab.informatik.uni-bremen.de/robokudo/robokudo_test_data
        to your workspace, which contains some example data from a kinect 360 in hi-res mode.
        """
        cr_fr_camera_config = robokudo.descriptors.camera_configs.config_filereader_playback.CameraConfig()
        cr_fr_camera_config.loop = True
        cr_fr_camera_config.target_ros_package = 'robokudo_test_data' # see note above for URL
        cr_fr_camera_config.target_dir = 'data'
        cr_fr_camera_config.kinect_height_fix_mode = True
        cr_fr_camera_config.color2depth_ratio = (0.5, 0.5)

        cr_fr_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_fr_camera_config,
            camera_interface=robokudo.io.file_reader_interface.RGBDFileReaderInterface(cr_fr_camera_config))

        # Restrict FOV of pointcloud to robustly get only one object
        pc_crop_config = robokudo.annotators.pointcloud_crop.PointcloudCropAnnotator.Descriptor()
        pc_crop_config.parameters.min_x = -0.3
        pc_crop_config.parameters.max_x = 0.3

        seq = robokudo.pipeline.Pipeline("FileReaderPipeline")
        seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=cr_fr_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(descriptor=pc_crop_config),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
            ])
        return seq
