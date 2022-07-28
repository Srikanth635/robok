import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator
from robokudo.annotators.cluster_pose_bb import ClusterPoseBBAnnotator

import robokudo.descriptors.camera_configs.config_tiago_wo_transform

import robokudo.io.camera_interface


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "demo"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """
        tiago_camera_config = robokudo.descriptors.camera_configs.config_tiago_wo_transform.CameraConfig()
        tiago_config = CollectionReaderAnnotator.Descriptor(
            camera_config=tiago_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(tiago_camera_config))

        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                # PipelineTrigger(),
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=tiago_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                ClusterPoseBBAnnotator(),
                # SlowAnnotator("SlowAnnotator",sleep_in_s=0),
            ])
        return seq
