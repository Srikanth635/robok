import py_trees

import robokudo.annotators.core


class Redraw(robokudo.annotators.core.BaseAnnotator):
    """
    Set the redraw flag on the pipeline this behavior to make the Visualizers show the latest visualization output.
    """

    def __init__(self, name="Redraw"):
        super().__init__(name=name)

    def update(self):
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        annotator_output_pipeline_map_buffer.map[self.get_parent_pipeline().name].redraw = True

        return py_trees.common.Status.SUCCESS
