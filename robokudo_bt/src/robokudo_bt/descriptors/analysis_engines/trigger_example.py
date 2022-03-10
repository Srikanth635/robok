import robokudo_bt.analysis_engine

from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.pipeline_trigger import PipelineTrigger
from robokudo_bt.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo_bt.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "trigger_example"

    def implementation(self):
        """
        Create a pipeline which includes a pipeline trigger. This will make the pipeline
        wait until a trigger (keypress) gets detected.
        """

        seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

        for annotator in [
            PipelineTrigger(),
            robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("SlowAnnotator"),
        ]:
            seq.add_child(annotator)

        return seq

