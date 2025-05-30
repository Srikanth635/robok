"""
Query handling annotator for RoboKudo.

This module provides an annotator that handles queries from external ROS nodes.
It supports:

* Spawning an action server for query handling
* Type-agnostic query processing
* Asynchronous query response
* Integration with ROS action system
* CAS annotation with query data

The module is used for:

* External system integration
* Query-based perception
* Interactive perception tasks
* Asynchronous data exchange
"""
import copy
import logging
import queue

import actionlib
import py_trees
import rospy

import robokudo.annotators.core
from robokudo.identifier import BBIdentifier
import robokudo_msgs.msg
from robokudo.cas import CASViews
import robokudo.defs


class QueryAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Handle external queries through ROS action server.

    This annotator spawns an action server that listens for queries from external
    ROS nodes. It annotates the CAS with received queries and supports type-agnostic
    query handling through configurable message types.

    :ivar query_service: Action server instance
    :type query_service: actionlib.SimpleActionServer
    :ivar feedback_instance: Feedback message template
    :type feedback_instance: robokudo_msgs.msg.QueryFeedback
    :ivar result_instance: Result message template
    :type result_instance: robokudo_msgs.msg.QueryResult
    :ivar action_type: Action message type
    :type action_type: type
    :ivar action_name: Action server name
    :type action_name: str
    """

    def __init__(self, name="QueryAnnotator",
                 feedback_instance=robokudo_msgs.msg.QueryFeedback(),
                 result_instance=robokudo_msgs.msg.QueryResult(),
                 action_type=robokudo_msgs.msg.QueryAction,
                 action_name="~query"):
        """Initialize the query annotator.

        :param name: Annotator name, defaults to "QueryAnnotator"
        :type name: str, optional
        :param feedback_instance: Feedback message template, defaults to QueryFeedback()
        :type feedback_instance: robokudo_msgs.msg.QueryFeedback, optional
        :param result_instance: Result message template, defaults to QueryResult()
        :type result_instance: robokudo_msgs.msg.QueryResult, optional
        :param action_type: Action message type, defaults to QueryAction
        :type action_type: type, optional
        :param action_name: Action server name, defaults to "~query"
        :type action_name: str, optional
        """
        super().__init__(name)
        self.query_service = None
        self.feedback_instance = feedback_instance
        self.result_instance = result_instance
        self.action_type = action_type
        self.action_name = action_name

    def initialise(self):
        """Initialize query handling.

        Sets up the action server if not already initialized.
        Stores server instance on blackboard for access by other nodes.

        :return: None
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

        blackboard = py_trees.Blackboard()
        self.action_server = blackboard.get(BBIdentifier.QUERY_SERVER)
        if self.action_server is None:
            # TODO the name should be under the node's namespace
            self.action_server = QueryActionServer(name=self.action_name,
                                                   feedback_instance=self.feedback_instance,
                                                   result_instance=self.result_instance,
                                                   action_type=self.action_type, )
            blackboard.set(BBIdentifier.QUERY_SERVER, self.action_server)

    def update(self):
        """Process new queries and update CAS.

        Checks for new queries from action server and updates CAS if found.
        Provides feedback about query status.

        :return: SUCCESS if query processed, RUNNING if waiting
        :rtype: py_trees.Status
        """
        self.rk_logger.debug("%s.update()" % (self.__class__.__name__))

        assert self.action_server is not None  # this should be initialized by now

        query = self.action_server.new_query
        if query:
            self.feedback_message = 'Query: ' + str(query)
            self.get_cas().set(CASViews.QUERY, query)
            self.action_server.start_processing()
            return py_trees.Status.SUCCESS

        self.feedback_message = 'Waiting for query'

        return py_trees.Status.RUNNING


class QueryReply(robokudo.annotators.core.BaseAnnotator):
    """Test class for generating empty query responses.

    Creates a single empty ObjectDesignator to test action server reply functionality.
    """

    def __init__(self, name="QueryReply"):
        """Initialize query reply generator.

        :param name: Annotator name, defaults to "QueryReply"
        :type name: str, optional
        """
        super().__init__(name=name)

    def initialise(self):
        """Initialize reply generator.

        :return: None
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

    def update(self):
        """Generate test query response.

        Creates an empty ObjectDesignator with a test pose and adds it to blackboard.

        :return: SUCCESS after generating response
        :rtype: py_trees.Status
        """
        self.rk_logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.Blackboard()
        result = robokudo_msgs.msg.QueryResult()
        od = robokudo_msgs.msg.ObjectDesignator()

        import geometry_msgs
        pose_stamped = geometry_msgs.msg.PoseStamped()

        pose_stamped.pose.position.x = 1
        pose_stamped.pose.position.y = 2
        pose_stamped.pose.position.z = 3

        pose_stamped.pose.orientation.x = 0
        pose_stamped.pose.orientation.y = 0
        pose_stamped.pose.orientation.z = 0
        pose_stamped.pose.orientation.w = 1

        od.pose.append(pose_stamped)
        result.res = [od]
        blackboard.set(BBIdentifier.QUERY_ANSWER, result)

        return py_trees.Status.SUCCESS


class GenerateQueryResult(robokudo.annotators.core.BaseAnnotator):
    """Generate query results from CAS annotations.

    This annotator reads annotations from the CAS and generates ObjectDesignators
    for query responses. It handles:

    * Converting annotations to ROS messages
    * Packaging object information
    * Setting query response on blackboard
    """

    def __init__(self, name="GenerateQueryResult"):
        """Initialize query result generator.

        :param name: Annotator name, defaults to "GenerateQueryResult"
        :type name: str, optional
        """
        super().__init__(name=name)

    def update(self):
        """Generate query result from current CAS annotations.

        For each ObjectHypothesis in CAS:
        * Creates ObjectDesignator
        * Adds color information if available
        * Adds classification if available
        * Adds pose information if available
        * Packages into query result

        :return: SUCCESS after generating result
        :rtype: py_trees.Status
        """
        blackboard = py_trees.Blackboard()
        annotations = self.get_cas().annotations
        object_hypotheses_count = 0
        query_result = []
        result = robokudo_msgs.msg.QueryResult()
        for annotation in annotations:
            if not isinstance(annotation, robokudo.types.scene.ObjectHypothesis):
                continue

            object_hypotheses_count += 1

            object_designator = robokudo_msgs.msg.ObjectDesignator()

            for oh_annotation in annotation.annotations:
                # TODO Rewrite with a generic conversion module for each of the types
                if isinstance(oh_annotation, robokudo.types.annotation.SemanticColor):
                    object_designator.color.append(oh_annotation.color)
                if isinstance(oh_annotation, robokudo.types.annotation.Classification):
                    object_designator.type = oh_annotation.classname

                if isinstance(oh_annotation, robokudo.types.annotation.PoseAnnotation):
                    import geometry_msgs
                    ps = geometry_msgs.msg.PoseStamped()

                    # TODO create PoseStamped and add it to the list
                    ps.pose.position.x = oh_annotation.translation[0]
                    ps.pose.position.y = oh_annotation.translation[1]
                    ps.pose.position.z = oh_annotation.translation[2]

                    ps.pose.orientation.x = oh_annotation.rotation[0]
                    ps.pose.orientation.y = oh_annotation.rotation[1]
                    ps.pose.orientation.z = oh_annotation.rotation[2]
                    ps.pose.orientation.w = oh_annotation.rotation[3]

                    # We assume that the pose annotation is in CAMERA coordinates
                    ps.header = copy.deepcopy(self.get_cas().get(CASViews.CAM_INFO).header)

                    object_designator.pose.append(ps)

                    object_designator.pose_source.append(oh_annotation.source)

            query_result.append(object_designator)
        result.res = query_result
        blackboard.set(BBIdentifier.QUERY_ANSWER, result)

        self.feedback_message = f"Send result for {object_hypotheses_count} object hypotheses"
        return py_trees.Status.SUCCESS


class QueryActionServer(object):
    """ROS action server for handling perception queries.

    Provides asynchronous query handling through ROS action interface.
    Manages query state and response generation.

    :ivar _action_name: Name of ROS action
    :type _action_name: str
    :ivar _as: Action server instance
    :type _as: actionlib.SimpleActionServer
    :ivar new_query: Latest received query
    :type new_query: robokudo_msgs.msg.QueryGoal
    :ivar query: Currently processing query
    :type query: robokudo_msgs.msg.QueryGoal
    :ivar _feedback: Feedback message template
    :type _feedback: robokudo_msgs.msg.QueryFeedback
    :ivar _result: Result message template
    :type _result: robokudo_msgs.msg.QueryResult
    """

    def __init__(self, name,
                 feedback_instance=robokudo_msgs.msg.QueryFeedback(),
                 result_instance=robokudo_msgs.msg.QueryResult(),
                 action_type=robokudo_msgs.msg.QueryAction):
        """Initialize the action server.

        :param name: Action name (topic)
        :type name: str
        :param feedback_instance: Feedback message template
        :type feedback_instance: robokudo_msgs.msg.QueryFeedback
        :param result_instance: Result message template
        :type result_instance: robokudo_msgs.msg.QueryResult
        :param action_type: Action message type
        :type action_type: type
        """
        self._action_name = name
        self._as = actionlib.SimpleActionServer(self._action_name, action_type,
                                                execute_cb=self.execute_cb, auto_start=False)
        self._as.start()
        self.reset_bookkeeping_vars()
        self.new_query = None
        self.query = None
        self.preempt_message_printed = False
        self._feedback = feedback_instance
        self._result = result_instance

    def reset_bookkeeping_vars(self):
        """Reset internal state variables.

        Clears query state and blackboard variables.

        :return: None
        """
        self.query = None
        self.new_query = None
        self.preempt_message_printed = False
        py_trees.Blackboard().set(BBIdentifier.QUERY_ANSWER, None)
        py_trees.Blackboard().set(BBIdentifier.QUERY_FEEDBACK, queue.Queue())
        py_trees.Blackboard().set(BBIdentifier.QUERY_PREEMPT_REQUESTED, False)
        py_trees.Blackboard().set(BBIdentifier.QUERY_PREEMPT_ACK, False)
        # feedback_queue : queue.Queue = py_trees.Blackboard().get(BBIdentifier.QUERY_FEEDBACK)
        # feedback_queue.queue.clear()

    def send_result(self, result):
        """Send action result and reset state.

        :param result: Query result to send
        :type result: robokudo_msgs.msg.QueryResult
        :return: None
        """
        self._result = result
        self.reset_bookkeeping_vars()

        self._as.set_succeeded(self._result)

    def is_active(self):
        """Check if query is being processed.

        :return: True if query active, False otherwise
        :rtype: bool
        """
        return self.query is not None

    def start_processing(self):
        """Start processing new query.

        Clears new query flag to indicate processing has started.

        :return: None
        """
        self.new_query = None

    def execute_cb(self, goal):
        """Action server execution callback.

        Handles:
        * Query reception and validation
        * Processing status monitoring
        * Preemption requests
        * Error handling
        * Result generation and sending

        :param goal: Query goal from client
        :type goal: robokudo_msgs.msg.QueryGoal
        :return: None
        """
        # Warning: Exception happening in this callback might not crash your program and hide.
        # When it is not executed completely, look for lines that throw.

        # publish info to the console for the user
        rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
        rk_logger.info(f"Received query: {goal}")
        self.new_query = goal
        self.query = goal

        rate = rospy.Rate(50)  # in hz

        # Wait until the QueryAnnotator has called start_processing on the AS.
        rk_logger.info(f"Begin waiting for new_query")
        while self.new_query is not None:
            rate.sleep()

        feedback_queue: queue.Queue = py_trees.Blackboard().get(BBIdentifier.QUERY_FEEDBACK)

        rk_logger.info(f"Start watching")
        while not rospy.is_shutdown():
            # Check if preempt is ready to be completed
            preempted_acknowledged = py_trees.Blackboard().get(BBIdentifier.QUERY_PREEMPT_ACK)
            if preempted_acknowledged is True:
                self.reset_bookkeeping_vars()
                self._as.set_preempted()
                return

            # Check for errors
            if robokudo.utils.error_handling.get_blackboard_exception() is not None:
                rk_logger.info(f"QI catched error")
                # Atleast one of the annotators failed - Abort and reset exception conditions
                self.reset_bookkeeping_vars()

                exception_text = str(robokudo.utils.error_handling.get_blackboard_exception())
                robokudo.utils.error_handling.clear_blackboard_exception()
                self._as.set_aborted(text=exception_text)
                return

            # Check for preempt request and put request info on the Tree
            # Atleast one of the Annotators/Behaviors have to acknowledge in order
            # finish the preemption
            if self._as.is_preempt_requested() and not self.preempt_message_printed:
                rk_logger.info(f"Query Interface received preempt request")
                self.preempt_message_printed = True
                py_trees.Blackboard().set(BBIdentifier.QUERY_PREEMPT_REQUESTED, True)
                continue

            # Check for feedback messages to be sent
            try:
                self._feedback.status = feedback_queue.get_nowait()
                self._as.publish_feedback(self._feedback)
            except queue.Empty:
                pass

            answer = py_trees.Blackboard().get(BBIdentifier.QUERY_ANSWER)
            if answer is not None:
                break

            rate.sleep()
        rk_logger.info(f"Send: {answer}")
        self.send_result(answer)
