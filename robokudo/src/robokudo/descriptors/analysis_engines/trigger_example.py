import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.pipeline_trigger import PipelineTrigger
from robokudo.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "trigger_example"

    def implementation(self):
        """
        Create a pipeline which includes a pipeline trigger. This will make the pipeline
        wait until a trigger (keypress) gets detected.
        """

        seq = robokudo.pipeline.Pipeline("RWPipeline")

        for annotator in [
            PipelineTrigger(),
            robokudo.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("SlowAnnotator"),
        ]:
            seq.add_child(annotator)

        return seq

