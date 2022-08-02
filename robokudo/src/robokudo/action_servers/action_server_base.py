"""
Base module for implementing a ros action server.
"""
import logging
from abc import abstractmethod

import actionlib


class ActionServerBase:
    """
    A base class for ros action servers.
    """
    node_name = "action_server"
    action_server_name = f"{node_name}_action"

    def __init__(self, action_type, feedback_type, result_type, auto_start: bool = True):
        """
        Initialize a ros action server.

        Parameter
        ---------
        action_type:
            a ros action
        feedback_type:
            a ros action feedback
        result_type:
            a ros action result
        """
        self.logger = logging.getLogger(self.node_name)
        self._feedback_message = feedback_type()
        self._result = result_type()
        self._action_server = actionlib.SimpleActionServer(
            name=self.action_server_name,
            ActionSpec=action_type,
            execute_cb=self._on_receive,
            auto_start=False)
        self.logger.info("initialized")
        if auto_start:
            self.start_server()

    def start_server(self):
        """
        Start the ros action server.
        """
        self._action_server.start()
        self.logger.info("running...")

    def _on_receive(self, goal):
        """
        Callback method to receive goals.

        Parameters
        ----------
        goal:
            goal received from a client
        """
        success = self._compute_result(goal=goal)
        if success:
            self._action_server.set_succeeded(self._result)
            self.logger.info(f"successfully processed goal: {goal}")
        else:
            self.logger.warning(f"failed to process goal: {goal}")

    @abstractmethod
    def _compute_result(self, goal) -> bool:
        """
        Compute result and send feedback messages if desired.

        During computation, regularly call self._check_for_preempt(), set self._feedback_message,
        and call self._send_feedback(). Finally, set self._result.

        Returns
        -------
        success: bool
            if computation was successful
        """
        pass

    def _check_for_preempt(self) -> bool:
        """
        Check if preempt was requested.

        Returns
        -------
        preempt_requested: bool
            if preempt was requested.
        """
        if self._action_server.is_preempt_requested():
            self._action_server.set_preempted()
            self.logger.info("preempt was requested, stopping to process current goals")
            return True
        return False

    def _send_feedback(self):
        """
        Send the currently set feedback to the client.
        """
        self._action_server.publish_feedback(self._feedback_message)
