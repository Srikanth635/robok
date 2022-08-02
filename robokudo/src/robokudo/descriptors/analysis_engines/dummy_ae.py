import robokudo.analysis_engine

from robokudo.annotators.dummy_annotator import DummyAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "dummy_ae"

    def implementation(self):
        """
        Create a basic pipeline that does tabletop segmentation
        """
        dummy_config = DummyAnnotator.Descriptor(dummy_param="dummy")

        seq = robokudo.pipeline.Pipeline("RWPipeline")
        seq.add_children(
            [
                DummyAnnotator(descriptor=dummy_config)
            ])
        return seq
