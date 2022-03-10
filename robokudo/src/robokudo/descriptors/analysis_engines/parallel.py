import robokudo.analysis_engine

from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.pipeline_trigger import PipelineTrigger
from robokudo.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "parallel"

    def implementation(self):
        """
        Create a pipeline two parallel annotators
        """

        seq = robokudo.pipeline.Pipeline("RWPipeline")
        # parallel = py_trees.composites.Parallel()
        parallel = robokudo.tree_components.better_parallel.Parallel(
            policy=robokudo.tree_components.better_parallel.ParallelPolicy.SuccessOnAll(synchronise=True))
        parallel.add_children(
            [
                # py_trees.behaviours.Count(name="Annotator A", fail_until=-1, running_until=30, success_until=1000),
                # py_trees.behaviours.Count(name="Annotator B", fail_until=-1, running_until=15, success_until=1000)
                SlowAnnotator("Slow1Annotator", sleep_in_s=4),
                SlowAnnotator("Slow2Annotator", sleep_in_s=2)
            ]
        )

        for annotator in [
            PipelineTrigger(),
            robokudo.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("FastAnnotator", sleep_in_s=1),
            parallel,
            SlowAnnotator("Slow3Annotator", sleep_in_s=2),
        ]:
            seq.add_child(annotator)

        return seq
