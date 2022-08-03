"""
Module showing an example AnalysisEngine that uses a ros action server.
"""

from dataclasses import dataclass

import robokudo.io
from robokudo_msgs.msg import DummyAction, DummyGoal
from robokudo.action_servers.dummy_server import ActionServer
from robokudo.types.scene import DummyHypothesis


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

    def _process_result(self, goal, result):
        """
        Process the result received from the action server.
        Called when a result was received.
        """
        self.rk_logger.info(f"processing result: {result}...")
        dummy_hypothesis = DummyHypothesis()
        dummy_hypothesis.id = "test-object"
        dummy_hypothesis.source = self.descriptor.parameters.server_name
        dummy_hypothesis.goal = goal
        dummy_hypothesis.result = result
        self.get_cas().annotations.append(dummy_hypothesis)
        print(self.get_cas().annotations)
