import py_trees
from rclpy.logging import get_logger

import robokudo.defs
import robokudo.utils.error_handling
from robokudo.identifier import BBIdentifier


class ActionServerActive(py_trees.behaviour.Behaviour):
    """
    Check if the ActionServer is currently active and processes a goal.
    """

    def __init__(self, name="ActionServerActive"):
        super().__init__(name=name)

    def update(self):
        blackboard = py_trees.blackboard.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.common.Status.FAILURE

        if action_server.is_active():
            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.FAILURE


class ActionServerCheck(py_trees.behaviour.Behaviour):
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
        blackboard = py_trees.blackboard.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.common.Status.FAILURE

        if action_server.is_active():
            return py_trees.common.Status.RUNNING

        return py_trees.common.Status.SUCCESS


class ActionServerNoPreemptRequest(py_trees.behaviour.Behaviour):
    """
    Check if the ActionServer has been requested to be preempted.
    Returns SUCCESS, if no preempt request is stored onto the Blackboard.
    Returns FAILURE when preempt request is detected. It will also ACKNOWLEDGE the preempt request in order to make
    the action server preempt the goal properly.
    """

    def __init__(self, name="ActionServerNoPreemptRequest"):
        super().__init__(name=name)

    def update(self):
        blackboard = py_trees.blackboard.Blackboard()
        if blackboard.get(BBIdentifier.QUERY_PREEMPT_REQUESTED):
            blackboard.set(BBIdentifier.QUERY_PREEMPT_ACK, True)
            return py_trees.common.Status.FAILURE
        else:
            return py_trees.common.Status.SUCCESS


class AbortGoal(py_trees.behaviour.Behaviour):
    def __init__(self, name="AbortGoal", msg="Goal has been aborted"):
        super().__init__(name=name)
        self.msg = msg

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        raise Exception(self.msg)


class RunningUntilExceptionHandled(py_trees.behaviour.Behaviour):
    def __init__(self, name="RunningUntilExceptionHandled", msg="Running Until Exception Handled"):
        super().__init__(name=name)
        self.msg = msg

    def update(self):
        # No exception set yet? All good.
        if not robokudo.utils.error_handling.has_blackboard_exception():
            return py_trees.common.Status.SUCCESS

        # Exception was already initialized but is None? All good.
        if robokudo.utils.error_handling.get_blackboard_exception() is None:
            return py_trees.common.Status.SUCCESS

        self.feedback_message = "Waiting for exception handling"
        return py_trees.common.Status.RUNNING


class ActionServerPresentAndDone(py_trees.behaviour.Behaviour):
    def __init__(self, name="ActionServerPresentAndDone"):
        super().__init__(name=name)
        self.rk_logger = get_logger(robokudo.defs.PACKAGE_NAME)

    def update(self):
        blackboard = py_trees.blackboard.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            # print("No ActionServer(AS) found - Skipping all following checks that are AS related")
            return py_trees.common.Status.SUCCESS

        self.rk_logger.debug("ActionServer in pipeline!")

        # The Action Server has to pick up the exception and deliver it to the client. Wait until that happened.
        if robokudo.utils.error_handling.has_blackboard_exception() and \
                robokudo.utils.error_handling.get_blackboard_exception() is not None:
            self.rk_logger.info("ActionServer needs to deliver exception")
            return py_trees.common.Status.RUNNING

        # If the Action Server is still processing the current goal, wait.
        # It's the responsibility of the rest of the tree to send the goal or re-iterate without
        # calling *this* Behavior again.
        if action_server.is_active():
            self.rk_logger.info("ActionServer needs to finish current goal.")
            return py_trees.common.Status.RUNNING

        return py_trees.common.Status.SUCCESS
