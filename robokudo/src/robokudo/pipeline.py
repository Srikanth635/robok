"""
Pipeline implementation for RoboKudo.

This module provides the Pipeline class, which is a specialized version of py_trees'
Sequence behavior. A Pipeline manages its own Common Analysis Structure (CAS) and
provides visualization capabilities for its annotators.

Key features:

* Automatic CAS management for each pipeline iteration
* Visualization support through annotator outputs
* Helper methods for accessing annotators and CAS
* Nested pipeline support with proper scoping
"""

import logging
from timeit import default_timer

import py_trees
import rclpy

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.defs
import robokudo.utils.tree
from robokudo.annotators.outputs import AnnotatorOutputs
from robokudo.cas import CAS


class Pipeline(py_trees.composites.Sequence):
    """
    A RoboKudo pipeline composed of annotators with its own CAS.

    A Pipeline is a specialized sequence behavior that manages a Common Analysis
    Structure (CAS) for its annotators. It provides visualization capabilities
    and helper methods for accessing annotators and CAS data.

    :ivar cas: The Common Analysis Structure for this pipeline
    :type cas: :class:`robokudo.cas.CAS`
    :ivar cas_start_timer: Timer for measuring pipeline execution time
    :type cas_start_timer: float
    :ivar rk_logger: Logger instance for this pipeline
    :type rk_logger: :class:`logging.Logger`
    """

    def __init__(self, name="Sequence", children=None, *args, **kwargs):
        super().__init__(name, memory=True, children=children)
        """
        Initialize the pipeline.

        :param name: Name of the pipeline, defaults to "Sequence"
        :type name: str
        :param children: List of child behaviors, defaults to None
        :type children: list, optional
        """
        self.cas = None
        self.cas_start_timer = None
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

        self.create_new_cas()
        # self.update_gui_for_this_pipeline = False
        # self.annotator_outputs = AnnotatorOutputs()

    def create_new_cas(self):
        """
        Create a new Common Analysis Structure (CAS) for this pipeline.
        Also resets the execution timer.
        """
        self.cas = CAS()
        self.cas_start_timer = default_timer()

    def setup(self, timeout: float = None, node: rclpy.node.Node = None, visitor=None):
        """Set up the pipeline and its annotator outputs.

        Creates output structures for all annotators in the pipeline and
        marks them for initial rendering.

        :param timeout: Setup timeout in seconds
        :type timeout: float
        :param node: a ros node
        :type node: rclpy.node.Node
        :param visitor:
        :type visitor:
        :return: True if setup was successful
        :rtype: bool
        """
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap))
        if self.name not in annotator_output_pipeline_map_buffer.map:
            annotator_output_pipeline_map_buffer.map[self.name] = AnnotatorOutputs()

        annotators = self.get_annotators()
        for a in annotators:
            a.add_self_to_annotator_output_struct()
        annotator_output_pipeline_map_buffer.map[self.name].redraw = True
        return True

    def get_cas(self):
        """
        Get the pipeline's Common Analysis Structure.

        :return: The pipeline's CAS
        :rtype: :class:`robokudo.cas.CAS`
        """
        return self.cas

    def get_annotators(self):
        """
        Get all annotators in this pipeline.

        Returns a list of all annotators in this pipeline, including those
        nested in other behaviors (except other pipelines).

        :return: List of annotators
        :rtype: list[:class:`robokudo.annotators.core.BaseAnnotator`]
        """
        # return [child for child in self.children if isinstance(child, robokudo_bt.annotators.core.BaseAnnotator)]
        return [child for child in self.pipeline_children()
                if isinstance(child, robokudo.annotators.core.BaseAnnotator)]

    def pipeline_children(self):
        """Get all children of this pipeline.

        Returns a list of all children in this pipeline, stopping at nested
        Pipeline objects. The order is given by utils.tree.behavior_iterate_except_type.

        :return: List of child behaviors
        :rtype: list[:class:`py_trees.behaviour.Behaviour`]
        """
        return [child for child in
                robokudo.utils.tree.behavior_iterate_except_type(self, Pipeline)]

    def update(self):
        """
        Update the pipeline's state.

        Handles pipeline execution status and triggers GUI updates on failure.

        :return: Execution status
        :rtype: :class:`py_trees.common.Status`
        """
        super().update()
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)
        if self.status == py_trees.common.Status.FAILURE:
            self.rk_logger.debug("%s: Previous execution was a failure. Update GUI." % self.status)
            blackboard = py_trees.blackboard.Blackboard()
            annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
            annotator_output_pipeline_map_buffer.map[self.name].redraw = True

    def terminate(self, new_status):
        """Handle pipeline termination.

        Called when the pipeline switches to a non-RUNNING state. Updates GUI
        on success and logs execution time statistics.

        :param new_status: New execution status
        :type new_status: :class:`py_trees.common.Status`
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

        if new_status == py_trees.common.Status.SUCCESS:
            blackboard = py_trees.blackboard.Blackboard()
            annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
            annotator_output_pipeline_map_buffer.map[self.name].redraw = True

        if new_status == py_trees.common.Status.SUCCESS or new_status == py_trees.common.Status.FAILURE:
            self.feedback_message = f'Processing took {(default_timer() - self.cas_start_timer):.4f}s'
            self.rk_logger.debug(f'Pipeline Processing took in total {(default_timer() - self.cas_start_timer):.4f}s')
            self.cas_start_timer = default_timer()
