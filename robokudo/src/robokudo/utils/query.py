import py_trees
import robokudo_msgs.action
import queue
from robokudo.identifier import BBIdentifier

class QueryHandler(object):
    """
    QueryHandler provides an interface to interact with the ROS Action-based query interface.
    This wrapper eases the use of the various Blackboard variables devoted to the communication with the query interface.
    """
    def __init__(self):
        pass

    @staticmethod
    def init_feedback_queue():
        blackboard = py_trees.blackboard.Blackboard()
        feedback_queue = blackboard.get(BBIdentifier.QUERY_FEEDBACK)
        if feedback_queue is None :
            feedback_queue = queue.Queue()
            blackboard.set(BBIdentifier.QUERY_FEEDBACK, feedback_queue)

    @staticmethod
    def get_feedback_queue() -> queue.Queue:
        QueryHandler.init_feedback_queue()

        blackboard = py_trees.blackboard.Blackboard()
        return blackboard.get(BBIdentifier.QUERY_FEEDBACK)

    @staticmethod
    def send_feedback(feedback : robokudo_msgs.action.Query.Feedback):
        """
        Add feedback to the feedback queue, ready to be sent.
        """
        feedback_queue = QueryHandler.get_feedback_queue()
        feedback_queue.put(feedback)


    @staticmethod
    def send_answer(result):
        if not isinstance(result, robokudo_msgs.action.Query.Result):
            raise TypeError(f"Expected standard RoboKudo Query Result type. Got {type(result)}."
                            "If you want to send other results, use QueryHandler.send_arbitrary_answer")

        QueryHandler.send_arbitrary_answer(result)

    @staticmethod
    def send_arbitrary_answer(result):
        blackboard = py_trees.blackboard.Blackboard()
        blackboard.set(BBIdentifier.QUERY_ANSWER, result)
