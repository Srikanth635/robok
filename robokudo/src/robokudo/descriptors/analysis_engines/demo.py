import py_trees.composites
import rclpy

import robokudo.analysis_engine
import robokudo.pipeline

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator
from robokudo.annotators.image_ret import  SaveCameraDataAnnotator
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

        node = rclpy.create_node("yolo_annotator_node")

        # Ensure that your descriptor (yolo_descriptor) is properly configured.
        yolo_descriptor = YoloAnnotator.Descriptor()
        # (Set parameters on yolo_descriptor as needed, for example:)
        yolo_descriptor.parameters.ros_pkg_path = "robokudo"
        yolo_descriptor.parameters.weights_path = "/home/femi/Documents/best.pt"

        yolo_descriptor.parameters.id2name_json_path = "/home/femi/yolo.json"
        yolo_descriptor.parameters.threshold = 0.5
        yolo_descriptor.parameters.precision_mode=True
        #yolo_descriptor.parameters.global_with_visualization = True
        # ... set any other parameters as needed
        yolo_descriptor.parameters.sam_model = "mobile_sam.pt"

        # Instantiate the annotator by passing the node and descriptor:
        node = rclpy.create_node("yolo_annotator_node")



        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children([
            robokudo.idioms.pipeline_init(),
            CollectionReaderAnnotator(descriptor=kinect_config),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            # Here we add the YOLO annotator for primary navigation.
            YoloAnnotator(node, descriptor=yolo_descriptor),
            PointcloudCropAnnotator(),
            PlaneAnnotator(),
            PointCloudClusterExtractor(),
            ZeroShotClfAnnotator(),
            # Additional annotators (e.g., QueryAnnotator, ActionServerCheck) can be added if needed.
        ])
        return seq
