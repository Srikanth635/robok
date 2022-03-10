import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "simple_with_parameters"

    def implementation(self):
        image_preprocessor_config = ImagePreprocessorAnnotator.Descriptor()
        image_preprocessor_config.parameters.depth_trunc = 4.5

        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(),
                ImagePreprocessorAnnotator("ImagePreprocessor", descriptor=image_preprocessor_config),
                SlowAnnotator("SlowAnnotator"),
            ])

        return seq
