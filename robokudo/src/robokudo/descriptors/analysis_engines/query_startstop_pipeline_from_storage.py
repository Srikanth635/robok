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

import robokudo.idioms
from robokudo.annotators.vis import Redraw
from robokudo.behaviours.action_server_checks import ActionServerCheck, ActionServerNoPreemptRequest, AbortGoal


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "query_startstop_pipeline_from_storage"

    def implementation(self):
        """
        This pipeline sets up an Action Server which allows an external caller to activate continuous perception
        that can be stoped by preempting the Action Server
        """

        cr_storage_camera_config = robokudo.descriptors.camera_configs.config_mongodb_playback.CameraConfig()
        cr_storage_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_storage_camera_config,
            camera_interface=robokudo.io.storage_reader_interface.StorageReaderInterface(cr_storage_camera_config))

        processing_sequence = py_trees.Sequence()
        processing_sequence.add_children([
            CollectionReaderAnnotator(descriptor=cr_storage_config),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            PointcloudCropAnnotator(),
            PlaneAnnotator(),
            PointCloudClusterExtractor(),
            Redraw(),
            ActionServerNoPreemptRequest(),
            py_trees.decorators.Inverter(py_trees.behaviours.SuccessEveryN("Fail Sim after 30 iter", n=30))
        ])

        pipeline = robokudo.pipeline.Pipeline("StoragePipeline")
        pipeline.add_children(
            [
                robokudo.idioms.pipeline_init(),
                robokudo.annotators.query.QueryAnnotator(),
                py_trees.decorators.Condition(child=processing_sequence, status=py_trees.Status.FAILURE),
                AbortGoal(),
            ])

        return pipeline
