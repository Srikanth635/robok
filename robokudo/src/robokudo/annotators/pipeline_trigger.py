"""Pipeline execution control through triggers.

This module provides an annotator for:

* Controlling pipeline execution with triggers
* Waiting for external signals via blackboard
* Resetting trigger state after activation

.. note::
   The pipeline will remain in RUNNING state until triggered.
"""
import py_trees

import robokudo.annotators


class PipelineTrigger(robokudo.annotators.core.BaseAnnotator):
    """Pipeline execution controller using triggers.

    This annotator:
    
    * Waits for trigger signal on blackboard
    * Returns RUNNING until triggered
    * Resets trigger after activation
    
    .. note::
       The trigger is accessed via "pipeline_trigger" on the blackboard.
    """

    def __init__(self, name="PipelineTrigger"):
        """Initialize the pipeline trigger.

        :param name: Name of this annotator instance, defaults to "PipelineTrigger"
        :type name: str, optional
        """
        super().__init__(name)

    def update(self):
        """Check trigger state and control pipeline execution.

        The method:
        
        * Reads trigger state from blackboard
        * Returns SUCCESS if triggered
        * Resets trigger to False
        * Returns RUNNING if not triggered

        :return: SUCCESS if triggered, RUNNING otherwise
        :rtype: py_trees.Status
        """
        self.rk_logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.blackboard.Blackboard()
        pipeline_trigger = blackboard.get("pipeline_trigger")

        if pipeline_trigger:
            blackboard.set("pipeline_trigger", False)
            return py_trees.Status.SUCCESS

        return py_trees.Status.RUNNING
