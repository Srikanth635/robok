"""
Module showing an example AnalysisEngine that uses a ros action server.
"""

from dataclasses import dataclass
import py_trees
from timeit import default_timer as timer

import rospy
import actionlib

import robokudo.io
from robokudo_msgs.msg import DummyAction, DummyGoal
from robokudo.action_servers.dummy_server import DummyServer


class DummyAnnotator(robokudo.annotators.core.BaseAnnotator):
    """
    An AnalysisEngine that demonstrates how to use a ros action server.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):

        def __init__(self, dummy_param):
            class Parameters:
                def __init__(self):
                    self.dummy_param = dummy_param

            self.parameters = Parameters()

    def __init__(self, descriptor, name="DummyAnnotator", wait_for_result: bool = False):
        super(DummyAnnotator, self).__init__(name, descriptor)
        self.wait_for_results = wait_for_result
        self._action_client = None
        self._start_timer = None
        self._last_result = None
        self._last_feedback = None
        self._result_is_novel = False

    def setup(self, timeout):
        """
        Setup annotator to receive data from an action server.
        Delayed initialisation. For example ROS pub/sub, drivers, etc.
        """
        success = self._connect_to_action_server(timeout=timeout)
        return success

    def update(self):
        """
        Receive data from action server.
        Called every time the behavior is ticked.
        """
        if self._start_timer is None:
            self._start_timer = timer()

        self._send_goal(goal=32)
        if self.wait_for_results:
            self._action_client.wait_for_result()

        if self._result_is_novel:
            self.feedback_message = "received novel data from action server"
            self._result_is_novel = False
            return py_trees.Status.SUCCESS
        else:
            self.feedback_message = "receiving data from action server..."
            return py_trees.Status.RUNNING

    def _send_goal(self, goal: int):
        """
        Send a goal to the action server.
        """
        goal_msg = DummyGoal(dummy_goal=goal)
        self._action_client.send_goal(
            goal_msg,
            feedback_cb=self._feedback_callback,
            done_cb=self._get_result_callback)

    def _feedback_callback(self, feedback_msg):
        """
        Receive feedback from the action server.
        """
        self._last_feedback = feedback_msg.percentage
        self.rk_logger.debug(f"received feedback: {self._last_feedback}%")

    def _get_result_callback(self, status, result):
        """
        Get result from action server.
        """
        self._last_result = result.dummy_results
        self._result_is_novel = True
        self.rk_logger.info(f"received result (status: {status}): {self._last_result}")

    def _connect_to_action_server(self, timeout: int = 3):
        """
        Connect to an action server.
        """
        self._action_client = actionlib.SimpleActionClient(DummyServer.action_name, DummyAction)
        success = self._action_client.wait_for_server(timeout=rospy.Duration(secs=timeout))
        return success
