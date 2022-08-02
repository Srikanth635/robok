"""
Module showing an example for how to set up a ros action server.
"""
import logging

import actionlib
import rospy
from robokudo_msgs.msg import DummyAction, DummyFeedback, DummyResult, DummyGoal


class DummyServer:
    """
    A dummy server that demonstrates how to create a ros action server.
    """
    node_name = "dummy_server"
    action_server_name = f"{node_name}_action"
    _feedback_message: DummyFeedback
    _result: DummyResult

    def __init__(self):
        self.logger = logging.getLogger(self.node_name)
        self._action_server = actionlib.SimpleActionServer(
            name=self.action_server_name,
            ActionSpec=DummyAction,
            execute_cb=self._on_receive,
            auto_start=False)
        self._feedback_message = DummyFeedback()
        self._result = DummyResult()
        self._action_server.start()
        self.logger.info("initialized")

    def _on_receive(self, goal: DummyGoal):
        """
        Callback method to receive goals.
        """
        success = True
        for i in range(1, goal.dummy_goal):
            if self._action_server.is_preempt_requested():
                self._action_server.set_preempted()
                self.logger.info("preempt was requested, stopping to process current goals")
                success = False
                break

            self._feedback_message.percentage = i / goal.dummy_goal
            self._action_server.publish_feedback(self._feedback_message)

            self._result.dummy_results.append(f"goal {i}")

        if success:
            self.logger.info(f"successfully processed goal: {goal}")
            self._action_server.set_succeeded(self._result)


if __name__ == '__main__':
    rospy.init_node('dummy_server')
    server = DummyServer()
    rospy.spin()
