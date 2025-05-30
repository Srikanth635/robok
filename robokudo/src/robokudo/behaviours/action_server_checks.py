"""
Action server monitoring behaviors for RoboKudo behavior trees.

This module provides behaviors for monitoring and controlling ROS action servers
in RoboKudo. It includes behaviors for:

* Checking action server activity state
* Handling preemption requests
* Managing goal abortion
* Exception handling

These behaviors are typically used in pipelines that interact with ROS action
servers to ensure proper state management and error handling.
"""
import py_trees

import robokudo.utils.error_handling
from robokudo.identifier import BBIdentifier


class ActionServerActive(py_trees.Behaviour):
    """
    A behavior that checks if an action server is active.

    This behavior monitors the action server's state and returns:
    * SUCCESS if the server is active and processing a goal
    * FAILURE if the server is not found or not active

    :ivar name: Name of the behavior node
    :type name: str
    """

    def __init__(self, name="ActionServerActive"):
        """
        Initialize the ActionServerActive behavior.

        :param name: Name of the behavior node, defaults to "ActionServerActive"
        :type name: str, optional
        """
        super().__init__(name=name)

    def update(self) -> py_trees.common.Status:
        """
        Check if the action server is active.

        This method:
        * Retrieves the action server from the blackboard
        * Checks if it exists and is active
        * Returns appropriate status based on server state

        :return: SUCCESS if server is active, FAILURE otherwise
        :rtype: py_trees.common.Status
        """
        blackboard = py_trees.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.Status.FAILURE

        if action_server.is_active():
            return py_trees.Status.SUCCESS

        return py_trees.Status.FAILURE


class ActionServerCheck(py_trees.Behaviour):
    """
    A behavior that monitors action server state transitions.

    This behavior is used to ensure proper pipeline synchronization with
    action server state. It returns:
    * RUNNING if the server is active (processing a goal)
    * FAILURE if the server is not found
    * SUCCESS if the server is no longer active

    This prevents pipelines from proceeding until action server processing
    is complete.

    :ivar name: Name of the behavior node
    :type name: str
    """

    def __init__(self, name="ActionServerCheck"):
        """
        Initialize the ActionServerCheck behavior.

        :param name: Name of the behavior node, defaults to "ActionServerCheck"
        :type name: str, optional
        """
        super().__init__(name=name)

    def update(self) -> py_trees.common.Status:
        """
        Check action server state.

        This method:
        * Retrieves the action server from the blackboard
        * Returns RUNNING if server is active
        * Returns FAILURE if server not found
        * Returns SUCCESS if server is no longer active

        :return: Status based on server state
        :rtype: py_trees.common.Status
        """
        blackboard = py_trees.Blackboard()
        action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if action_server is None:
            return py_trees.Status.FAILURE

        if action_server.is_active():
            return py_trees.Status.RUNNING

        return py_trees.Status.SUCCESS


class ActionServerNoPreemptRequest(py_trees.Behaviour):
    """
    A behavior that handles action server preemption requests.

    This behavior monitors for preemption requests and handles them by:
    * Checking if a preempt request exists on the blackboard
    * Acknowledging the request if found
    * Returning appropriate status to trigger preemption

    :ivar name: Name of the behavior node
    :type name: str
    """

    def __init__(self, name="ActionServerNoPreemptRequest"):
        """
        Initialize the ActionServerNoPreemptRequest behavior.

        :param name: Name of the behavior node, defaults to "ActionServerNoPreemptRequest"
        :type name: str, optional
        """
        super().__init__(name=name)

    def update(self) -> py_trees.common.Status:
        """
        Check for and handle preemption requests.

        This method:
        * Checks the blackboard for preemption requests
        * Acknowledges requests if found
        * Returns FAILURE to trigger preemption on request
        * Returns SUCCESS if no preemption requested

        :return: FAILURE if preemption requested, SUCCESS otherwise
        :rtype: py_trees.common.Status
        """
        blackboard = py_trees.Blackboard()
        if blackboard.get(BBIdentifier.QUERY_PREEMPT_REQUESTED):
            blackboard.set(BBIdentifier.QUERY_PREEMPT_ACK, True)
            return py_trees.Status.FAILURE
        else:
            return py_trees.Status.SUCCESS


class AbortGoal(py_trees.Behaviour):
    """
    A behavior that aborts the current goal with an error message.

    This behavior raises an exception that is caught and stored on the
    blackboard to trigger goal abortion. It is used to explicitly
    terminate goals with a specified error message.

    :ivar name: Name of the behavior node
    :type name: str
    :ivar msg: Error message for goal abortion
    :type msg: str
    """

    def __init__(self, name="AbortGoal", msg="Goal has been aborted"):
        """
        Initialize the AbortGoal behavior.

        :param name: Name of the behavior node, defaults to "AbortGoal"
        :type name: str, optional
        :param msg: Error message for goal abortion, defaults to "Goal has been aborted"
        :type msg: str, optional
        """
        super().__init__(name=name)
        self.msg = msg

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self) -> py_trees.common.Status:
        """
        Abort the current goal.

        This method raises an exception with the specified message.
        The exception is caught by the decorator and stored on the
        blackboard.

        :raises Exception: Always raises an exception with the abort message
        :return: Never returns due to exception
        :rtype: py_trees.common.Status
        """
        raise Exception(self.msg)


class RunningUntilExceptionHandled(py_trees.Behaviour):
    """
    A behavior that waits for exception handling to complete.

    This behavior monitors the blackboard for active exceptions and
    returns RUNNING until they are cleared. It is used to prevent
    further processing until error conditions are resolved.

    :ivar name: Name of the behavior node
    :type name: str
    :ivar msg: Status message for waiting state
    :type msg: str
    """

    def __init__(self, name="RunningUntilExceptionHandled", msg="Running Until Exception Handled"):
        """
        Initialize the RunningUntilExceptionHandled behavior.

        :param name: Name of the behavior node, defaults to "RunningUntilExceptionHandled"
        :type name: str, optional
        :param msg: Status message for waiting state, defaults to "Running Until Exception Handled"
        :type msg: str, optional
        """
        super().__init__(name=name)
        self.msg = msg

    def update(self) -> py_trees.common.Status:
        """
        Check if exception handling is complete.

        This method:
        * Checks for active exceptions on the blackboard
        * Returns SUCCESS if no exceptions are present
        * Returns RUNNING if exceptions still need handling

        :return: SUCCESS if no exceptions, RUNNING otherwise
        :rtype: py_trees.common.Status
        """
        if robokudo.utils.error_handling.get_blackboard_exception() is None:
            return py_trees.Status.SUCCESS

        self.feedback_message = "Waiting for exception handling"
        return py_trees.Status.RUNNING
