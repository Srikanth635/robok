import robokudo_bt.analysis_engine

from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo_bt.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "simple_with_parameters"

    def implementation(self):
        image_preprocessor_config = ImagePreprocessorAnnotator.Descriptor()
        image_preprocessor_config.parameters.depth_trunc = 4.5

        seq = robokudo_bt.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(),
                ImagePreprocessorAnnotator("ImagePreprocessor", descriptor=image_preprocessor_config),
                SlowAnnotator("SlowAnnotator"),
            ])

        return seq
