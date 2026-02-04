from typing import Any

import py_trees
import robokudo_msgs.action
import queue
from robokudo.identifier import BBIdentifier
from robokudo_msgs.action import Query


class QueryHandler(object):
    """
    QueryHandler provides an interface to interact with the ROS Action-based query interface.
    This wrapper eases the use of the various Blackboard variables devoted to the communication with the query interface.
    """
    @staticmethod
    def init_feedback_queue() -> None:
        blackboard = py_trees.blackboard.Blackboard()
        try:
            feedback_queue = blackboard.get(BBIdentifier.QUERY_FEEDBACK)
        except KeyError:
            feedback_queue = None
        if feedback_queue is None:
            feedback_queue = queue.Queue()
            blackboard.set(BBIdentifier.QUERY_FEEDBACK, feedback_queue)

    @staticmethod
    def get_feedback_queue() -> queue.Queue:
        QueryHandler.init_feedback_queue()

        blackboard = py_trees.blackboard.Blackboard()
        return blackboard.get(BBIdentifier.QUERY_FEEDBACK)

    @staticmethod
    def send_feedback(feedback: robokudo_msgs.action.Query.Feedback) -> None:
        """
        Add a feedback part of the Query msg to the feedback queue, ready to be sent.
        """
        feedback_queue = QueryHandler.get_feedback_queue()
        feedback_queue.put(feedback)

    @staticmethod
    def send_feedback_str(feedback_str: str) -> None:
        """
        Add a simple string to the feedback to the feedback queue, ready to be sent.
        """
        feedback_msg = Query.Feedback()
        feedback_msg.feedback = feedback_str
        QueryHandler.send_feedback(feedback_msg)

    @staticmethod
    def send_answer(result: robokudo_msgs.action.Query.Result) -> None:
        if not isinstance(result, robokudo_msgs.action.Query.Result):
            raise TypeError(f"Expected standard RoboKudo Query Result type. Got {type(result)}."
                            "If you want to send other results, use QueryHandler.send_arbitrary_answer")

        QueryHandler.send_arbitrary_answer(result)

    @staticmethod
    def send_arbitrary_answer(result: Any) -> None:
        blackboard = py_trees.blackboard.Blackboard()
        blackboard.set(BBIdentifier.QUERY_ANSWER, result)

    @staticmethod
    def preempt_requested() -> bool:
        blackboard = py_trees.blackboard.Blackboard()
        try:
            is_requested = blackboard.get(BBIdentifier.QUERY_PREEMPT_REQUESTED)
        except KeyError:
            is_requested = False
        return is_requested


    @staticmethod
    def acknowledge_preempt_request() -> None:
        blackboard = py_trees.blackboard.Blackboard()
        blackboard.set(BBIdentifier.QUERY_PREEMPT_ACK, True)
