import py_trees

import robokudo.analysis_engine
from robokudo.annotators.blur import BlurAnnotator
from robokudo.annotators.cluster_color import ClusterColorAnnotator

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator

import robokudo.descriptors.camera_configs.config_mongodb_playback
import robokudo.io.storage_reader_interface
import robokudo.annotators.query
from robokudo.behaviours.action_server_active import ActionServerActive
from robokudo.behaviours.goal_canceled import GoalCanceled

import robokudo.idioms


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "query_demo_from_storage"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """

        cr_storage_camera_config = robokudo.descriptors.camera_configs.config_mongodb_playback.CameraConfig()
        cr_storage_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_storage_camera_config,
            camera_interface=robokudo.io.storage_reader_interface.StorageReaderInterface(cr_storage_camera_config))

        seq = robokudo.pipeline.Pipeline("StoragePipeline")
        seq.add_children(
            [
                robokudo.idioms.pipeline_init(),
                robokudo.annotators.query.QueryAnnotator(),
                CollectionReaderAnnotator(descriptor=cr_storage_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                ClusterColorAnnotator(),
                robokudo.annotators.query.QueryReply(),
            ])

        return seq
        # as_check = py_trees.Sequence("AS Check Abort")
        # as_check.add_children([ActionServerActive(), GoalCanceled()])
        #
        # as_pipeline_selector = py_trees.Selector("AS Abort or Pipeline")
        # as_pipeline_selector.add_children([as_check, seq])
        #
        # return as_pipeline_selector
