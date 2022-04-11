import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.pointcloud_cluster_extractor import PointCloudClusterExtractor
from robokudo.annotators.pointcloud_crop import PointcloudCropAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "demo_from_storage"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """
        cr_storage_config = CollectionReaderAnnotator.Descriptor()
        cr_storage_config.parameters.interface_type = 'StorageReader'

        seq = robokudo.pipeline.Pipeline("StoragePipeline")
        seq.add_children(
            [
                # PipelineTrigger(),
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=cr_storage_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                PointcloudCropAnnotator(),
                PlaneAnnotator(),
                PointCloudClusterExtractor(),
                # SlowAnnotator("SlowAnnotator",sleep_in_s=0),
            ])
        return seq
