import py_trees
import robokudo.utils.error_handling


class GoalCanceled(py_trees.Behaviour):
    def __init__(self, name="GoalCanceled"):
        super(GoalCanceled, self).__init__(name=name)

    def initialise(self):
        # self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        pass

    def update(self):
        # self.rk_logger.debug("%s.update()" % (self.__class__.__name__))
        if robokudo.utils.error_handling.get_blackboard_exception() is not None:
            return py_trees.Status.SUCCESS

        return py_trees.Status.FAILURE
