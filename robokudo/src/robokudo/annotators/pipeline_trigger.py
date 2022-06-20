import py_trees

import robokudo.annotators


class PipelineTrigger(robokudo.annotators.core.BaseAnnotator):
    """
    This annotator basically gives you a way to wait for a 'trigger'
    before a pipeline should start.
    It basically just returns RUNNING until it received the trigger from the blackboard.
    """
    def __init__(self, name="PipelineTrigger"):
        super(PipelineTrigger, self).__init__(name)

    def update(self):
        self.rk_logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.blackboard.Blackboard()
        pipeline_trigger = blackboard.get("pipeline_trigger")

        if pipeline_trigger:
            blackboard.set("pipeline_trigger", False)
            return py_trees.Status.SUCCESS

        return py_trees.Status.RUNNING
