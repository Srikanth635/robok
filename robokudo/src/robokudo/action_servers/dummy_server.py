"""
Module showing an example for how to set up a ros action server.
"""
from robokudo.action_servers.action_server_base import ActionServerBase
from robokudo_msgs.msg import DummyAction, DummyFeedback, DummyResult


class ActionServer(ActionServerBase):
    """
    A dummy server that demonstrates how to create a ros action server.
    """

    node_name = "dummy_server"
    action_server_name = f"{node_name}_action"

    def __init__(self):
        super().__init__(action_type=DummyAction, feedback_type=DummyFeedback,
                         result_type=DummyResult)

    def _compute_result(self, goal) -> bool:
        success = True
        for i in range(1, goal.dummy_goal):
            preempt_requested = super()._check_for_preempt()
            if preempt_requested:
                success = False
                break

            self._feedback_message.percentage = i / goal.dummy_goal
            super()._send_feedback()

            self._result.dummy_results.append(f"goal {i}")
        return success
