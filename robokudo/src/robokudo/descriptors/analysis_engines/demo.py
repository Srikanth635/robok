import py_trees.composites
import rclpy

import robokudo.analysis_engine
import robokudo.pipeline

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator

from robokudo_zero_shot_classification.annotators.zero_shot_classification import ZeroShotClfAnnotator


from robokudo.descriptors.camera_configs.config_mongodb_playback import CameraConfig

from robokudo.io.storage_reader_interface import StorageReaderInterface

from robokudo_yolo.annotators.YoloAnnotator import YoloAnnotator


import robokudo.descriptors.camera_configs.config_kinect_robot_wo_transform
import robokudo.io.camera_interface
import robokudo.idioms


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "demo"

    def implementation(self):
        """
        Create a pipeline that does tabletop segmentation and integrates primary navigation
        using a YOLO annotator.
        """
        kinect_camera_config = robokudo.descriptors.camera_configs.config_kinect_robot_wo_transform.CameraConfig()
        kinect_config = CollectionReaderAnnotator.Descriptor(
            camera_config=kinect_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(kinect_camera_config))




        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children([
            robokudo.idioms.pipeline_init(),
            CollectionReaderAnnotator(descriptor=kinect_config),
            ImagePreprocessorAnnotator("ImagePreprocessor"),

            PointcloudCropAnnotator(),
            PlaneAnnotator(),
            PointCloudClusterExtractor(),

        ])
        return seq
