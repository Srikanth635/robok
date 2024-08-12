import robokudo.analysis_engine
from robokudo.annotators.camera_viewpoint_visualizer import CameraViewpointVisualizer
from robokudo.annotators.cluster_color import ClusterColorAnnotator

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.object_hypothesis_visualizer import ObjectHypothesisVisualizer
from robokudo.annotators.object_knowledge_visualizer import ObjectKnowledgeVisualizer
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator

import robokudo.descriptors.camera_configs.config_mongodb_playback

import robokudo.io.storage_reader_interface

import robokudo.behaviours.clear_errors

import robokudo.idioms
from robokudo.annotators.static_object_detector import StaticObjectDetectorAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "object_knowledge_from_storage"

    def implementation(self):
        cr_storage_camera_config = robokudo.descriptors.camera_configs.config_mongodb_playback.CameraConfig()
        cr_storage_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_storage_camera_config,
            camera_interface=robokudo.io.storage_reader_interface.StorageReaderInterface(cr_storage_camera_config))

        sod = StaticObjectDetectorAnnotator.Descriptor()
        sod.parameters.bounding_box_x = 397
        sod.parameters.bounding_box_y = 126
        sod.parameters.bounding_box_width = 49
        sod.parameters.bounding_box_height = 106
        sod.parameters.create_pose_annotation = True
        sod.parameters.pose_use_euler_angles = False
        sod.parameters.position_x = 0.2020410562464292
        sod.parameters.position_y = -0.10916767217331147
        sod.parameters.position_z = 1.095503650235392
        sod.parameters.rotation_x = 0.5745206288180745
        sod.parameters.rotation_y = 0.666488383502241
        sod.parameters.rotation_z = -0.3599883019817597
        sod.parameters.rotation_w = 0.31004468090154913
        sod.parameters.class_name = "Mug"

        seq = robokudo.pipeline.Pipeline("StoragePipeline")
        seq.add_children(
            [
                robokudo.idioms.pipeline_init(),
                CollectionReaderAnnotator(descriptor=cr_storage_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                StaticObjectDetectorAnnotator(descriptor=sod),
                ObjectHypothesisVisualizer(),
                ObjectKnowledgeVisualizer(),
                ClusterColorAnnotator(),
            ])
        return seq
