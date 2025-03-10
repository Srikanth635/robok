import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator
from robokudo.annotators.cluster_pose_bb import ClusterPoseBBAnnotator
from robokudo.annotators.cluster_pose_pca import ClusterPosePCAAnnotator
from robokudo.annotators.cluster_color import ClusterColorAnnotator
from robokudo.annotators.camera_viewpoint_visualizer import CameraViewpointVisualizer


import robokudo.descriptors.camera_configs.config_tiago

import robokudo.io.camera_interface
import robokudo.idioms
from robokudo.annotators.query import QueryReply, GenerateQueryResult


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "demo"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """
        tiago_camera_config = robokudo.descriptors.camera_configs.config_tiago.CameraConfig()
        tiago_config = CollectionReaderAnnotator.Descriptor(
            camera_config=tiago_camera_config,
            camera_interface=robokudo.io.camera_interface.KinectCameraInterface(tiago_camera_config))

        # pc_crop_config = PointcloudCropAnnotator.Descriptor()
        # pc_crop_config.parameters.


        seq = robokudo.pipeline.Pipeline("ContPipeline")
        seq.add_children(
            [
                robokudo.idioms.pipeline_init(),

                robokudo.annotators.query.QueryAnnotator(),

                CollectionReaderAnnotator(descriptor=tiago_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                # ClusterPoseBBAnnotator(),
                ClusterPosePCAAnnotator(),

                GenerateQueryResult(),
                QueryReply(),
            ])
        return seq
