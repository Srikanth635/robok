import py_trees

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


import robokudo.descriptors.camera_configs.config_mongodb_playback
import robokudo.io.storage_reader_interface
import robokudo.tree_components.better_parallel
import robokudo.idioms

from robokudo.annotators.query import QueryReply, GenerateQueryResult


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "tiago_demo_from_storage"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """
        cr_storage_camera_config = robokudo.descriptors.camera_configs.config_mongodb_playback.CameraConfig()
        cr_storage_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_storage_camera_config,
            camera_interface=robokudo.io.storage_reader_interface.StorageReaderInterface(cr_storage_camera_config))

        pre = py_trees.Sequence("Preprocessing")
        pre.add_children([
            CollectionReaderAnnotator(descriptor=cr_storage_config),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
        ])

        parallel = robokudo.tree_components.better_parallel.Parallel(
            policy=robokudo.tree_components.better_parallel.ParallelPolicy.SuccessOnAll(synchronise=True))
        parallel.add_children(
            [
                ClusterColorAnnotator(),
                ClusterPosePCAAnnotator(),
            ]
        )
        annotators = py_trees.Sequence("Annotators")
        annotators.add_children([
            PointcloudCropAnnotator(),
            PlaneAnnotator(),
            PointCloudClusterExtractor(),
            parallel,
        ])

        seq = robokudo.pipeline.Pipeline("ContPipeline")
        seq.add_children(
            [
                robokudo.idioms.pipeline_init(),

                # robokudo.annotators.query.QueryAnnotator(),
                pre,
                annotators,

                # GenerateQueryResult(),
                # QueryReply(),
            ])
        return seq
