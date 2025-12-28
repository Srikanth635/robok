"""
Base module for implementing ROS action servers in RoboKudo.

This module provides a base class for creating ROS action servers that can:

* Handle action goals and feedback
* Process client requests asynchronously
* Support preemption of running goals
* Manage server lifecycle (initialization, starting, etc.)

The base class abstracts common action server functionality while allowing
specific implementations through subclassing.
"""
import logging
import time
import timeit
from abc import abstractmethod

import actionlib

from robokudo import defs


class ActionServerBase:
    """
    A base class for implementing ROS action servers.

    This class provides the core functionality needed to create ROS action servers
    in RoboKudo. It handles:

    * Server initialization and startup
    * Goal reception and processing
    * Feedback and result message management
    * Preemption support

    Subclasses must implement the _compute_result method to define specific
    server behavior.

    :ivar logger: Logger instance for this action server
    :type logger: logging.Logger
    :ivar _feedback: Feedback message type for the action
    :type _feedback: Any
    :ivar _result: Result message type for the action
    :type _result: Any
    :ivar _action_server: The ROS action server instance
    :type _action_server: actionlib.SimpleActionServer
    :ivar _feedback_msg: Current feedback message instance
    :type _feedback_msg: Any
    :ivar _result_msg: Current result message instance
    :type _result_msg: Any
    """
    ros_pkg_name = defs.PACKAGE_NAME
    name = "action_server"

    def __init__(self, action, feedback, result, auto_start: bool = True):
        """
        Initialize a ROS action server.

        :param action: The ROS action type for this server
        :type action: Any
        :param feedback: The feedback message type for this action
        :type feedback: Any
        :param result: The result message type for this action
        :type result: Any
        :param auto_start: Whether to automatically start the server after initialization, defaults to True
        :type auto_start: bool, optional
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
        Start the ROS action server.

        Initializes feedback and result message instances and starts
        the underlying ROS action server.
        """
        self.logger.info("starting...")
        self._feedback_msg = self._feedback()
        self._result_msg = self._result()
        self._action_server.start()
        self.logger.info("running...")

    def _on_receive(self, goal):
        """
        Callback method executed when a new goal is received.

        Processes the goal by calling _compute_result and handles success/failure
        cases appropriately.

        :param goal: The goal received from a client
        :type goal: Any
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
        Compute result for a received goal.

        This abstract method must be implemented by subclasses to define how
        goals are processed. During computation, implementations should:

        * Regularly call self._check_for_preempt() to handle preemption
        * Update self._feedback_msg with progress information
        * Call self._send_feedback() to publish feedback
        * Set self._result_msg with the final result

        :param goal: The goal to process
        :type goal: Any
        :return: True if goal was processed successfully, False otherwise
        :rtype: bool
        """
        pass

    def _check_for_preempt(self) -> bool:
        """
        Check if the current goal has been preempted.

        If preemption is requested, marks the goal as preempted and stops
        processing.

        :return: True if preemption was requested, False otherwise
        :rtype: bool
        """
        if self._action_server.is_preempt_requested():
            self._action_server.set_preempted()
            self.logger.info("preempt was requested, stopping to process current goals")
            return True
        return False

    def _send_feedback(self):
        """
        Send the current feedback message to the action client.

        Publishes the current state of self._feedback_msg to update
        clients on goal processing progress.
        """
        self._action_server.publish_feedback(self._feedback_msg)
