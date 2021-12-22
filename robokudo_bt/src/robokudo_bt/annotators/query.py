import actionlib
import py_trees
import rospy
import std_srvs.srv

import robokudo_bt.annotators.core
from robokudo_bt.identifier import BBIdentifier
import robokudo_msgs.msg
from robokudo_bt.cas import CASViews

# TODO Shutdown node cleanly to terminate the program properly
class QueryAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="QueryAnnotator"):
        super(QueryAnnotator, self).__init__(name)
        self.query_service = None
        self.action_server = None

    def initialise(self):
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

        blackboard = py_trees.Blackboard()
        self.action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if self.action_server is None:
            # TODO the name should be under the node's namespace
            self.action_server = QueryActionServer("~/query")
            blackboard.set(BBIdentifier.QUERY_SERVER, self.action_server)

    def update(self):
        self.logger.debug("%s.update()" % (self.__class__.__name__))

        assert self.action_server is not None  # this should be initialized by now

        query = self.action_server.query
        if query:
            self.feedback_message = 'Query: ' + query
            self.get_cas().set(CASViews.QUERY, query)
            return py_trees.Status.SUCCESS

        self.feedback_message = 'Waiting for query'

        return py_trees.Status.RUNNING


class QueryReply(py_trees.Behaviour):
    def __init__(self, name="QueryReply"):
        super(QueryReply, self).__init__(name=name)

    def initialise(self):
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

    def update(self):
        self.logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.Blackboard()
        blackboard.set(BBIdentifier.QUERY_ANSWER, "Foobar")

        return py_trees.Status.SUCCESS


class QueryActionServer(object):
    # create messages that are used to publish feedback/result
    _feedback = robokudo_msgs.msg.QueryFeedback()
    _result = robokudo_msgs.msg.QueryResult()

    def __init__(self, name):
        self._action_name = name
        self._as = actionlib.SimpleActionServer(self._action_name, robokudo_msgs.msg.QueryAction,
                                                execute_cb=self.execute_cb, auto_start=False)
        self._as.start()
        self.query = None

    def send_result(self, result):
        self._result.result = result
        self._as.set_succeeded(self._result)
        self.query = None

    def execute_cb(self, goal):
        # publish info to the console for the user
        rospy.loginfo('Received query: %s' % goal.query)
        self.query = goal.query

        blackboard = py_trees.Blackboard()

        rate = rospy.Rate(5)  # in hz

        answer = None
        while True:
            answer = blackboard.get(BBIdentifier.QUERY_ANSWER)
            if answer is not None:
                break

            rate.sleep()

        self._result.result = answer

        # Reset values for action server communication
        blackboard.set(BBIdentifier.QUERY_ANSWER, None)
        self.query = None

        self._as.set_succeeded(self._result)
