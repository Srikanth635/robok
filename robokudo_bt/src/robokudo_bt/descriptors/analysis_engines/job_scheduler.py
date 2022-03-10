import py_trees

import robokudo_bt.analysis_engine

from robokudo_bt.annotators.collection_reader import CollectionReaderAnnotator
from robokudo_bt.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo_bt.annotators.testing import SlowAnnotator


class AnalysisEngine(robokudo_bt.analysis_engine.AnalysisEngineInterface):
    def name(self):
        return "job_scheduler"

    def implementation(self):
        """
        Create a pipeline which can schedule different perception tasks
        """

        seq = robokudo_bt.pipeline.Pipeline("RWPipeline")

        job_scheduling = py_trees.Sequence("Job Scheduling")
        job_scheduling.add_child(robokudo_bt.tree_components.job_scheduler.TogglingJobScheduler())

        # Create the default job with all possible annotators to get a reference in the JobScheduler
        # to all the instances
        job = py_trees.Sequence("Job")
        job.add_children([
            CollectionReaderAnnotator(),
            ImagePreprocessorAnnotator(),
            SlowAnnotator("Slow1"),
            SlowAnnotator("Slow2"),
            SlowAnnotator("Slow3"),
        ])

        job_scheduling.add_child(job)

        seq.add_children([
            robokudo_bt.annotators.outputs.ClearAnnotatorOutputs(),
            job_scheduling,
        ])

        return seq
