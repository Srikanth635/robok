import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.storage import StorageWriter


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "storage"

    def implementation(self):
        """
        Create a basic pipeline that records perceived sensor data
        """

        seq = robokudo.pipeline.Pipeline()
        seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
                StorageWriter(),
            ])
        return seq
