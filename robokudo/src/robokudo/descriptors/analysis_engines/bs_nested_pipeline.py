import py_trees

import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator
from robokudo.annotators.testing import SlowAnnotator

import robokudo.descriptors.camera_configs.config_kinect_robot
import robokudo.descriptors.camera_configs.config_unreal_vision_bridge

import robokudo.io.camera_interface
import robokudo.io.storage_reader_interface


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "simple_with_parameters"

    def implementation(self):
        cr_rw_camera_config = robokudo.descriptors.camera_configs.config_kinect_robot.CameraConfig()
        cr_rw_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_rw_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(cr_rw_camera_config))
        cr_bs_camera_config = robokudo.descriptors.camera_configs.config_unreal_vision_bridge.CameraConfig()
        cr_bs_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_bs_camera_config,
            camera_interface=robokudo.io.camera_interface.UnrealVisionBridgeInterface(cr_bs_camera_config))

        image_preprocessor_config = ImagePreprocessorAnnotator.Descriptor()
        image_preprocessor_config.parameters.depth_trunc = 3

        # Create the nested BS pipeline
        bs_seq = robokudo.pipeline.Pipeline("BSPipeline")
        bs_seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=cr_bs_config),
                ImagePreprocessorAnnotator("ImagePreprocessor", descriptor=image_preprocessor_config),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                # SlowAnnotator("SlowAnnotator"),
            ])
        condition = py_trees.decorators.Condition(bs_seq)

        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=cr_rw_config),
                ImagePreprocessorAnnotator("ImagePreprocessor", descriptor=image_preprocessor_config),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                # SlowAnnotator("SlowAnnotator"),

                # add the BS pipeline which is allowed to return when it's successful
                condition
            ])

        return seq
