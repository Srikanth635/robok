from py_trees.behaviour import Behaviour
import robokudo.utils.error_handling
import py_trees


class ClearErrors(Behaviour):
    """
    Clear the errors written on the blackboard
    """

    def __init__(self, name="ClearErrors"):
        super().__init__(name=name)

    def initialise(self):
        pass

    def update(self):
        robokudo.utils.error_handling.clear_blackboard_exception()

        return py_trees.common.Status.SUCCESS



