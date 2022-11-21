import py_trees

from robokudo.identifier import BBIdentifier


class ActionServerActive(py_trees.Behaviour):
    """
    Check if the ActionServer is currently active and processes a goal.
    """
    def __init__(self, name="ActionServerActive"):
        super(ActionServerActive, self).__init__(name=name)

    def initialise(self):
        # self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        pass

    def update(self):
        # self.rk_logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.Status.FAILURE

        if action_server.is_active():
            return py_trees.Status.SUCCESS

        return py_trees.Status.FAILURE
