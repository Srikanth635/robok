import py_trees

import robokudo_bt.pipeline
import robokudo_bt.pipeline


class SetPipelineRedraw(py_trees.behaviour.Behaviour):
    """
    A Behavior that is used to indicate that the GUI output of the owning Pipeline
    should already render its AnnotatorOutputs in the next tick().
    This might be useful, if you want to render your current AnnotatorOutputs
    while still running the Pipeline.
    Put this Behavior directly as a child on a robokudo_bt.pipeline.Pipeline
    """
    def __init__(self, name="SetPipelineRedraw"):
        super(SetPipelineRedraw, self).__init__(name)

    def update(self):
        self.logger.debug("%s.update()" % self.__class__.__name__)

        pipeline = self.parent
        if not isinstance(pipeline, robokudo_bt.pipeline.Pipeline):
            self.logger.warning(
                "You've put a PipelineGUI behavior in your tree but your parent is not a Pipeline. Exiting...")
            return

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        annotator_output_pipeline_map_buffer.map[pipeline.name].redraw = True

        return py_trees.common.Status.SUCCESS
