import robokudo_bt.analysis_engine

from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo_bt.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "query"

    def implementation(self):
        """
        Create a pipeline which responds to a query
        """

        seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

        for annotator in [
            robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
            robokudo_bt.annotators.query.QueryAnnotator(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("SlowAnnotator"),
            robokudo_bt.annotators.query.QueryReply(),
        ]:
            seq.add_child(annotator)

        return seq

