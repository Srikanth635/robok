"""
GUI-related behavior tree components for RoboKudo.

This module provides behaviors that control GUI rendering and visualization
in RoboKudo pipelines. The behaviors can be used to trigger redrawing of
annotator outputs and manage pipeline visualization state.
"""

import py_trees

import robokudo.pipeline
import robokudo.pipeline


class SetPipelineRedraw(py_trees.behaviour.Behaviour):
    """
    A behavior that triggers GUI redraw of pipeline outputs.

    This behavior indicates that the GUI output of the owning Pipeline
    should render its AnnotatorOutputs in the next tick(). Useful when
    you want to render current AnnotatorOutputs while the Pipeline is
    still running.

    .. note::
        This behavior must be added directly as a child to a
        :class:`robokudo.pipeline.Pipeline` node.

    :ivar name: Name of the behavior, defaults to "SetPipelineRedraw"
    :type name: str
    """

    def __init__(self, name="SetPipelineRedraw"):
        """
        Initialize the behavior.

        :param name: Name of the behavior
        :type name: str
        """
        super().__init__(name)

    def update(self):
        """
        Execute the behavior's update step.

        Checks if the parent is a Pipeline and sets its redraw flag.
        Returns SUCCESS if redraw was set, FAILURE if parent is not
        a Pipeline.

        :return: Behavior execution status
        :rtype: :class:`py_trees.common.Status`
        """
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)

        pipeline = self.parent
        if not isinstance(pipeline, robokudo.pipeline.Pipeline):
            self.rk_logger.warning(
                "You've put a PipelineGUI behavior in your tree but your parent is not a Pipeline. Exiting...")
            return

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        annotator_output_pipeline_map_buffer.map[pipeline.name].redraw = True

        return py_trees.common.Status.SUCCESS
