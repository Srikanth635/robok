import py_trees

import robokudo_bt.analysis_engine

from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo_bt.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "nested_pipeline"

    def implementation(self):
        """
        Create a pipeline with a nested belief state pipeline
        """
        # create second 'pipeline
        second_seq = py_trees.composites.Sequence(name="BS Pipeline")
        second_seq.add_children([
            py_trees.behaviours.Count(name="Annotator A", fail_until=-1, running_until=9, success_until=10),
            py_trees.behaviours.Count(name="Annotator B", fail_until=-1, running_until=9, success_until=10),
            py_trees.behaviours.SuccessEveryN("Repeat Done?", 2)
        ])
        condition = py_trees.decorators.Condition(second_seq)

        seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

        for annotator in [
            robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator("ImagePreprocessor"),
            SlowAnnotator("SlowAnnotator"),
        ]:
            seq.add_child(annotator)

        seq.add_child(robokudo_bt.gui.SetPipelineRedraw())
        seq.add_child(condition)

        return seq
