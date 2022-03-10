import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "query"

    def implementation(self):
        """
        Create a pipeline which responds to a query
        """

        seq = robokudo.pipeline.Pipeline("RWPipeline")

        for annotator in [
            robokudo.annotators.outputs.ClearAnnotatorOutputs(),
            robokudo.annotators.query.QueryAnnotator(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("SlowAnnotator"),
            robokudo.annotators.query.QueryReply(),
        ]:
            seq.add_child(annotator)

        return seq

