import py_trees

from robokudo.identifier import BBIdentifier


class ActionServerActive(py_trees.Behaviour):
    """
    Check if the ActionServer is currently active and processes a goal.
    """

    def __init__(self, name="ActionServerActive"):
        super().__init__(name=name)

    def update(self):
        blackboard = py_trees.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.Status.FAILURE

        if action_server.is_active():
            return py_trees.Status.SUCCESS

        return py_trees.Status.FAILURE


class ActionServerCheck(py_trees.Behaviour):
    """
    Check if the ActionServer is currently active and processes a goal.
    Returns RUNNING, if ActionServer is active.
    Returns FAILURE when ActionServer can't be found
    Returns SUCCESS when ActionServer is not active anymore.

    This Behavior is mainly intended to make sure that a Pipeline doesn't finish and start
    the next iteration, when a query result hasn't been detected yet by the ActionServer Result monitoring process.
    """

    def __init__(self, name="ActionServerCheck"):
        super().__init__(name=name)

    def update(self):
        blackboard = py_trees.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.Status.FAILURE

        if action_server.is_active():
            return py_trees.Status.RUNNING

        return py_trees.Status.SUCCESS
