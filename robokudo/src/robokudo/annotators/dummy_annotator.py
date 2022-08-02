"""
Module showing an example AnalysisEngine that uses a ros action server.
"""

from dataclasses import dataclass

import robokudo.io
from robokudo_msgs.msg import DummyAction, DummyGoal
from robokudo.action_servers.dummy_server import ActionServer


class DummyAnnotator(robokudo.annotators.core.ActionClientAnnotator):
    """
    An AnalysisEngine that demonstrates how to use a ros action server.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):

        def __init__(self):
            class Parameters:
                def __init__(self):
                    self.server_name = ActionServer.action_server_name
                    self.action = DummyAction
                    self.wait_for_results = True
                    self.receive_timeout = 3

            self.parameters = Parameters()

    def __init__(self, descriptor=Descriptor, name="DummyAnnotator"):
        super(DummyAnnotator, self).__init__(name=name, descriptor=descriptor)

    def _create_goal_msg(self) -> DummyGoal:
        """
        Create a goal to send to the action server.
        Called in every update method call.
        """
        goal_msg = DummyGoal(dummy_goal=5)
        return goal_msg

    def _process_result(self):
        """
        Process the result received from the action server.
        Called when a result was received.
        """
        self.rk_logger.info(f"processing result: {self._last_result}")
        # todo: write result to CAS
        pass
