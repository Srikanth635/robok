import py_trees

import robokudo_bt.annotators


class PipelineTrigger(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="PipelineTrigger"):
        super(PipelineTrigger, self).__init__(name)

    def update(self):
        self.logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.blackboard.Blackboard()
        pipeline_trigger = blackboard.get("pipeline_trigger")

        if pipeline_trigger:
            blackboard.set("pipeline_trigger", False)
            return py_trees.Status.SUCCESS

        return py_trees.Status.RUNNING
