import robokudo_bt.analysis_engine

from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.plane import PlaneAnnotator
from robokudo_bt.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo_bt.annotators.pointcloud_crop import PointcloudCropAnnotator


class AnalysisEngine(robokudo_bt.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "demo"

    def implementation(self):
        """
        Create a pipeline with a nested belief state pipeline
        """

        seq = robokudo_bt.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                # PipelineTrigger(),
                robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                # SlowAnnotator("SlowAnnotator",sleep_in_s=0),
            ])
        return seq
