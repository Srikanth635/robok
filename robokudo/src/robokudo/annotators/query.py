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
    """
    This Annotator spawns an Action Server that listens for Queries from external ROS nodes.
    It will then annotate the CAS and put the Query into CASViews.QUERY.

    The Annotator and the Actionserver are type-agnostic, which means that you are not bound
    to a specific type of query. You can pass these from your AE to this QueryAnnotator.

    Look up the QueryReply Class to see how to the result is generated.
    """

    def __init__(self, name="QueryAnnotator",
                 feedback_instance=robokudo_msgs.msg.QueryFeedback(),
                 result_instance=robokudo_msgs.msg.QueryResult(),
                 action_type=robokudo_msgs.msg.QueryAction,
                 action_name="~query",
                 ):
        super().__init__(name)
        self.query_service = None
        self.feedback_instance = feedback_instance
        self.result_instance = result_instance
        self.action_type = action_type
        self.action_name = action_name

    def initialise(self):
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
    """
    A test class which simply generates an empty Query Answer to check
    if the Action server can reply properly.
    Create a single, empty Object Designator that will be send to the caller.
    """

    def __init__(self, name="QueryReply"):
        super().__init__(name=name)

    def initialise(self):
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

    def update(self):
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
    """
    This class reads in the annotations done by the previous Annotators
    and generates Object Designators from them.
    These will be placed into the Blackboard so that a running Query Action Server can pick the information
    up and send it as a query reply.
    """

    def __init__(self, name="GenerateQueryResult"):
        super().__init__(name=name)

    def update(self):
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
    def __init__(self, name,
                 feedback_instance=robokudo_msgs.msg.QueryFeedback(),
                 result_instance=robokudo_msgs.msg.QueryResult(),
                 action_type=robokudo_msgs.msg.QueryAction,
                 ):
        """
        Construct the action server to handle queries coming in via ROS actions.
        Please be aware, that action server callbacks are happening async to your Behavior Tree.
        This means, that changes in the state of the action server can happen at any time during the tree tick.

        :param name: the name of the action i.e the topic you can reach it with. For example: /robokudo/query
        :param feedback_instance: An instance of the feedback message for your Action
        :param result_instance:  An instance of the result message for your Action
        :param action_type: The type of your action. Not an instance! e.g. robokudo_msgs.msg.QueryAction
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
        self._result = result
        self.reset_bookkeeping_vars()

        self._as.set_succeeded(self._result)

    def is_active(self):
        return self.query is not None

    def start_processing(self):
        """
        Tell the ActionServer that we are now starting the execution and it can start the monitoring/response process.
        """
        self.new_query = None

    def execute_cb(self, goal):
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
