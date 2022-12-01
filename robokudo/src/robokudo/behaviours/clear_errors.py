import py_trees
import robokudo.utils.error_handling


class ClearErrors(py_trees.Behaviour):
    """
    Clear the errors written on the blackboard
    """

    def __init__(self, name="ClearErrors"):
        super(ClearErrors, self).__init__(name=name)

    def initialise(self):
        pass

    def update(self):
        robokudo.utils.error_handling.clear_blackboard_exception()

        return py_trees.Status.SUCCESS
