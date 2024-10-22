import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.object_hypothesis_visualizer import ObjectHypothesisVisualizer
import robokudo.descriptors.camera_configs.config_cv_camera_without_depth
import robokudo.io.camera_without_depth_interface

import robokudo.idioms


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "demo"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """
        cv_camera_config = robokudo.descriptors.camera_configs.config_cv_camera_without_depth.CameraConfig()
        cv_camera_config.device = 0     # usb webcam
        #cv_camera_config.device = "/home/mgandyra/workspace/ros/src/robokudo_mesh_generator/video/2024-02-21-094725.webm"
        #cv_camera_config.device = "/home/mgandyra/Downloads/PXL_20240402_111445235.jpg"
        #cv_camera_config.device = "https://raw.githubusercontent.com/cram2/pycram/refs/heads/dev/doc/images/boxy.gif"

        cv_camera_config.loop_mode = 1
        cv_camera_config.update_global_with_depth_parameter = True
        cv_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cv_camera_config,
            camera_interface=robokudo.io.camera_without_depth_interface.OpenCVCameraWithoutDepthInterface(
                cv_camera_config))

        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                robokudo.idioms.pipeline_init(),
                CollectionReaderAnnotator(descriptor=cv_config),
                ObjectHypothesisVisualizer(),
            ])
        return seq
