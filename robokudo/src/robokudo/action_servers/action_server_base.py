"""
Base module for implementing a ros action server.
"""
import logging
import time
import timeit
from abc import abstractmethod

import actionlib

from robokudo import defs


class ActionServerBase:
    """
    A base class for ros action servers.
    """
    ros_pkg_name = defs.PACKAGE_NAME
    name = "action_server"

    def __init__(self, action, feedback, result, auto_start: bool = True):
        """
        Initialize a ros action server.

        Parameter
        ---------
        action:
            a ros action
        feedback:
            a ros action feedback
        result:
            a ros action result
        """
        self.logger = logging.getLogger(self.ros_pkg_name)
        self._feedback = feedback
        self._result = result
        self._action_server = actionlib.SimpleActionServer(
            name=self.name,
            ActionSpec=action,
            execute_cb=self._on_receive,
            auto_start=False)
        self._feedback_msg = None
        self._result_msg = None
        self.logger.info("initialized")
        if auto_start:
            self.start_server()

    def start_server(self):
        """
        Start the ros action server.
        """
        self.logger.info("starting...")
        self._feedback_msg = self._feedback()
        self._result_msg = self._result()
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
        self.logger.info(f"received goal: {type(goal)}")
        start = time.time()
        success = self._compute_result(goal=goal)
        if success:
            self._action_server.set_succeeded(self._result_msg)
            end = time.time()
            self.logger.info(f"successfully computed result: {type(self._result_msg)}")
            self.logger.debug(f"computation took {end - start} seconds")
        else:
            self.logger.error(f"failed to compute result for goal: {type(goal)}")
        self._feedback_msg = self._feedback()
        self._result_msg = self._result()

    @abstractmethod
    def _compute_result(self, goal) -> bool:
        """
        Compute result and send feedback messages if desired.

        During computation, regularly call self._check_for_preempt(), set self._feedback_msg,
        and call self._send_feedback(). Finally, set self._result_msg.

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
        self._action_server.publish_feedback(self._feedback_msg)
