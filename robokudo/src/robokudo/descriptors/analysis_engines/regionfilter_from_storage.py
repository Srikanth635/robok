import robokudo.analysis_engine
from robokudo.annotators.camera_viewpoint_visualizer import CameraViewpointVisualizer
from robokudo.annotators.cluster_position import ClusterPositionAnnotator

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.pipeline_trigger import PipelineTrigger
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator
from rk_location.annotators.location import LocationAnnotator

import robokudo.descriptors.camera_configs.config_mongodb_playback

import robokudo.io.storage_reader_interface

import robokudo.behaviours.clear_errors

import robokudo.idioms
from robokudo.annotators.region_filter import RegionFilter


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "regionfilter_from_storage"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation based on predefined regions from semantic maps
        """
        cr_storage_camera_config = robokudo.descriptors.camera_configs.config_mongodb_playback.CameraConfig()
        cr_storage_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_storage_camera_config,
            camera_interface=robokudo.io.storage_reader_interface.StorageReaderInterface(cr_storage_camera_config))
        pc_crop_descriptor = PointcloudCropAnnotator.Descriptor()

        pc_crop_descriptor.parameters.min_x = -8.5
        pc_crop_descriptor.parameters.max_x = 20.5
        pc_crop_descriptor.parameters.min_y = -8
        pc_crop_descriptor.parameters.max_y = 8.5
        pc_crop_descriptor.parameters.min_z = -8.8
        pc_crop_descriptor.parameters.max_z = 8.8
        seq = robokudo.pipeline.Pipeline("StoragePipeline")
        seq.add_children(
            [
                # PipelineTrigger(),
                robokudo.idioms.pipeline_init(),
                CollectionReaderAnnotator(descriptor=cr_storage_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(descriptor=pc_crop_descriptor),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                ClusterPositionAnnotator(),
                RegionFilter(),
                LocationAnnotator(),
                # CameraViewpointVisualizer(),
            ])
        return seq
