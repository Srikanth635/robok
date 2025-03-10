import logging
import threading
import time
from abc import abstractmethod
from collections import defaultdict# noqa: B027ons import defaultdict
from typing import Optional, Any
from concurrent.futures import Future
import time
from rclpy.logging import get_logger
from rclpy.duration import Duration

from rclpy.action import ActionClient
import py_trees
import sensor_msgs
from robokudo.utils.module_loader import ModuleLoader
import robokudo.pipeline
import robokudo.cas
import robokudo.annotators.outputs
import robokudo.annotator_parameters
import robokudo.utils.tree
import robokudo.defs

from queue import Queue

"""
This module contains superclasses for annotators.  the two main superclasses are Base- and ThreadedAnnotator.
The first superclass provides convenience methods to access the CAS, 
the tree structure as well as GUI result related functionality.
The threaded annotator provides functionality to call long-running annotators without blocking the main thread.
"""


class BaseAnnotator(py_trees.behaviour.Behaviour):
    class Descriptor:
        class Parameters:
            None

        class Capabilities:
            def __init__(self):
                self.inputs = None
                self.outputs = None

        def __init__(self):
            param_class = self.Parameters

            # overwrite __getattr__ in current 'Parameters' class
            def get_attr_with_predefined_parameters(self, name):
                if name.startswith("global_"):
                    return getattr(robokudo.annotator_parameters.AnnotatorPredefinedParameters, name)
                else:
                    raise AttributeError(f"Unknown parameter with name <{name}>.")

            param_class.__getattr__ = get_attr_with_predefined_parameters

            self.parameters = param_class()
            self.capabilities = self.Capabilities()

    def __init__(self, name="Annotator", descriptor=Descriptor(),
                 ros_pkg_name: str = robokudo.defs.PACKAGE_NAME):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name)
        self.rk_logger = get_logger(ros_pkg_name)

        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        # self.rk_logger.debug("%s" % (get_line_context(self)))
        self.descriptor = descriptor

    def setup(self, timeout=None, node=None,visitor=None):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug(
            "%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

    def key_callback(self, key):
        self.rk_logger.debug("%s.keyCallback() got %i" % (self.__class__.__name__, key))

    def mouse_callback(self, event, x, y, flags, param):
        """
        This method is called whenever the mouse is interacting with the visualizer window.

        :param event: The event type. See cv2.EVENT_* constants.
        :param x: The x coordinate of the mouse click
        :param y: The y coordinate of the mouse click
        :param flags: Flags passed by OpenCV
        :param param: Parameters passed by OpenCV
        """
        self.rk_logger.debug("%s.mouseCallback() got %i at (%i,%i)" % (self.__class__.__name__, event, x, y))

    def get_cas(self) -> Optional[robokudo.cas.CAS]:
        """
        Get the CAS that is in the parent Robokudo pipeline.
        """
        return self.get_parent_pipeline().cas

    def get_parent_pipeline(self) -> Optional['robokudo.pipeline.Pipeline']:
        """
        Get the pipeline of this annotator
        """
        return robokudo.utils.tree.find_parent_of_type(self, robokudo.pipeline.Pipeline)

    def get_annotator_outputs(self) -> 'robokudo.annotators.outputs.AnnotatorOutputs':
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get(
            "annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap))

        pipeline = self.get_parent_pipeline()
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))
        return annotator_outputs

    def get_annotator_output_struct(self) -> 'robokudo.annotators.outputs.AnnotatorOutputStruct':
        annotator_outputs = self.get_annotator_outputs()
        # This check adds dynamically added annotators to the output struct that have
        # not been in the tree during the setup() of it.
        if self.name not in annotator_outputs.outputs:
            self.rk_logger.debug(f"Annotator {self.name} was not in AnnotatorOutput struct. Adding it now.")
            self.add_self_to_annotator_output_struct()
        return self.get_annotator_outputs().outputs[self.name]

    def add_self_to_annotator_output_struct(self):
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        annotator_output_pipeline_map_buffer.map[self.get_parent_pipeline().name].init_annotator(self.name)

    def get_class_name(self) -> str:
        """
        As opposed to self.name, this method will always yield the name of the class of self.
        :return: string with the class name
        """
        return type(self).__name__

    def get_data_from_analysis_scope(self, analysis_scope: list):
        """
        Look up the data to analyze based on a list of Types or String constants of typical RoboKudo data classes.
        Typical inputs will be CASView.X or types of Annotations like robokudo.types.scene.ObjectHypothesis.
        This method will look up the desired data from self.get_cas().

        You can for example use this method if your Annotator might analyze data on a Scene-Level
        or also on ObjectHypothesis, based on the current perception task context.

        Example:
        get_data_from_analysis_scope([CASViews.COLOR_IMAGE])
        =>
        {
            CASViews.COLOR_IMAGE : numpy.array([.. image data...])
        }

        get_data_from_analysis_scope([robokudo.types.scene.ObjectHypothesis])
        =>
        {
            robokudo.types.scene.ObjectHypothesis : [ObjectHypothesis1, ... ObjectHypothesisN]
        }

        :param analysis_scope: Non-empty list of data to target.
            Supported are attributes from CASView or subclasses of robokudo.types.core.Annotation.
        :return: A dict. The key equals the type you put into analysis_scope. The value is the corresponding data.
        :raise: ValueError, when result would return empty dict.
        """
        result = {}

        for content in analysis_scope:
            # CASViews are string values
            if isinstance(content, str):
                if content not in robokudo.cas.CASViews.__dict__.values():
                    self.rk_logger.warning(
                        "You have passed a string that is not defining a valid CASView from robokudo.cas.CASViews")
                result[content] = self.get_cas().get(content)
            elif issubclass(content, robokudo.types.core.Annotation):
                # We assume that typically only few annotations are requested here
                # Otherwise we should iterate over all annotations and filter once to save resources
                result[content] = self.get_cas().filter_annotations_by_type(content)
            else:
                self.rk_logger.error(f"Couldn't lookup data {content} - Unsupported type")

        if len(result) == 0:
            raise ValueError(
                f"Result list after scope look up is empty. Can't continue processing.Input was: {analysis_scope}")

        return result

    def init_time_recording(self):
        if not hasattr(self, '__times'):
            setattr(self, '__times', defaultdict(list))

    def set_time_recording(self, value, func="update"):
        timing_dict = getattr(self, "__times")
        timing_dict[func] = value

    #########################################################
    # Data publishing handling                               #
    #                                                        #
    # Collect float variables in your Annotators             #
    # that you want to analyze with external tools.          #
    # The following methods handle to publish these via ROS. #
    ##########################################################

    def shall_publish_variables(self) -> bool:
        """
        Is the descriptor of this Annotator suggesting to publish data?
        :return: True if variables shall be published, false otherwise
        """
        return hasattr(self.descriptor.parameters, "publish_variables") and \
               self.descriptor.parameters.publish_variables

    def setup_published_variables(self) -> None:
        """
        Setup the ROS Publisher and internal data structure if data shall be published

        :return: None
        """
        if self.shall_publish_variables():
            # TODO Rewrite so that the pipeline name is also included and updated on-the-fly
            self.variable_publisher = self.create_publisher(f'~{self.name}/published_variables', sensor_msgs.msg.JointState,
                                                      queue_size=10)
            self.published_variables = dict()

    def update_published_variable(self, name: str, value: float) -> None:
        """
        Store a value that shall be published whenever self.publish_variables() is called.

        :param name: identifier of the variable
        :param value: the actual value. *Must* be a float.
        """
        try:
            self.published_variables[name] = value
        except Exception as e:
            pass

    def setup_done_for_published_variables(self) -> bool:
        return hasattr(self, "published_variables") and isinstance(self.published_variables, dict)

    def publish_variables(self) -> None:
        """
        Publish all the collected variable updates at once.

        Use this function as a decorator (i.e. @robokudo.utils.decorators.publish_variables) on your update or
        compute method to automatically publish variables whenever the method is returning.

        This method will only work if you've set self.publish_variables = True in the Descriptor of your Annotator

        :return: None
        """
        if self.shall_publish_variables():
            if not self.setup_done_for_published_variables():
                self.setup_published_variables()

            # Create a joint state message to have a common data structure for all values
            msg = sensor_msgs.msg.JointState()
            msg.header.stamp = self.get_cas().get(
                robokudo.cas.CASViews.CAM_INFO).header.stamp  # This is always the time of recording the data.

            # msg.header.stamp = rospy.Time(self.get_cas().timestamp) # This might be the current time!
            for key, value in self.published_variables.items():
                msg.name.append(key)
                msg.position.append(value)

            try:
                self.variable_publisher.publish(msg)
            except Exception as e:
                self.rk_logger.warning(f"Caught exception {e} while publish_variables")


# This class is based on https://stackoverflow.com/a/32913813



class Worker(object):
    """
    Custom Worker/Thread class to be able to access occurred exceptions and returns
    to handle them in the caller process.
    """

    def __init__(self, fn, args=()):
        self.future = Future()
        self._fn = fn
        self._args = args

    def start(self, callback=None):
        self._callback = callback
        self.future.set_running_or_notify_cancel()
        thread = threading.Thread(target=self.run, args=())
        thread.start()
        return thread

    def run(self):
        try:
            self.future.set_result(self._fn(*self._args))
        except BaseException as e:
            self.future.set_exception(e)

        if (self._callback):
            self._callback(self.future.result())

class ThreadedAnnotator(BaseAnnotator):
    def __init__(self, name="ThreadedAnnotator", descriptor=BaseAnnotator.Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.compute_worker = None
        self.compute_worker_started = False
        self.compute_worker_thread = None


    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        self.compute_worker = Worker(self.compute)

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)
        if self.compute_worker.future.running():
            return py_trees.common.Status.RUNNING
        elif not self.compute_worker_started:
            self.compute_worker = Worker(self.compute)
            self.compute_worker_thread = self.compute_worker.start()
            self.compute_worker_started = True
            return py_trees.common.Status.RUNNING

        self.compute_worker_thread.join()
        self.compute_worker_started = False
        # exc = self.compute_worker.future.exception()
        result = self.compute_worker.future.result()

        if result is None:
            self.rk_logger.error("Your Annotator didn't return a Status. Please fix. Will return SUCCESS.")
            return py_trees.common.Status.SUCCESS

        return result

    def compute(self):
        """
        This method is doing the heavy lifting of the annotator, if it takes too long to run.
        """
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in seconds
        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        # TODO Handle running thread?
        self.rk_logger.debug(
            "%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))




@DeprecationWarning
class LegacyThreadedAnnotator(BaseAnnotator):
    def __init__(self, name="LegacyThreadedAnnotator", descriptor=BaseAnnotator.Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.compute_thread = None
        self.compute_thread_started = None
        self.success_queue = None
        self.feedback_message_queue = None

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        self.success_queue = Queue()
        self.feedback_message_queue = Queue()
        self.compute_thread = threading.Thread(target=self.compute,
                                               args=(
                                                   self.success_queue, self.feedback_message_queue))
        self.compute_thread_started = False
        self.feedback_message = ""

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)
        if self.compute_thread.is_alive():
            return py_trees.common.Status.RUNNING
        elif not self.compute_thread_started:
            self.compute_thread.start()
            self.compute_thread_started = True
            return py_trees.common.Status.RUNNING
        # else
        self.compute_thread.join()

        # annotator_outputs = self.get_annotator_outputs()
        # result_image = np.zeros((480, 640, 3), dtype="uint8")
        # result_image[:] = (0, 128, 0)
        #
        # import datetime
        # result_image = cv2.putText(result_image,
        #                            str(datetime.datetime.now()),
        #                            (50, 50),
        #                            cv2.FONT_HERSHEY_SIMPLEX,
        #                            0.5,
        #                            (0, 255, 0),
        #                            2)
        #
        # self.get_annotator_output_struct().set_image(result_image)

        # Read return value from the compute method
        assert (isinstance(self.success_queue, Queue))
        assert (isinstance(self.feedback_message_queue, Queue))

        if not self.feedback_message_queue.empty():
            self.feedback_message = self.feedback_message_queue.get()

        # success if no failure is set
        if self.success_queue.empty():
            return py_trees.common.Status.SUCCESS

        success_feedback = self.success_queue.get()
        if not success_feedback:
            return py_trees.common.Status.FAILURE

        if not isinstance(success_feedback, py_trees.Status):
            self.rk_logger.error("Your ThreadedAnnotator put a non-status value into the success_queue parameter")
            return py_trees.common.Status.FAILURE

        return success_feedback
        # return py_trees.common.Status.SUCCESS

    def compute(self, success: Queue, feedback_message: Queue):
        """
        This method is doing the heavy lifting of the annotator, if it takes to long to run.
        """
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s
        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug(
            "%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


class ActionClientAnnotator(BaseAnnotator):
    """
    An annotator base that can be used to work with a ros action server.
    """
    ros_pkg_name = robokudo.defs.PACKAGE_NAME

    # name = "action_client_annotator"

    class Descriptor(BaseAnnotator.Descriptor):

        def __init__(self):
            class Parameters:
                def __init__(self):
                    self.server_name = None  # The name of the topic of the targeted action server
                    self.server_ros_pkg = None
                    self.start_server = False
                    self.action = None  # The Action TYPE of the targeted Action Server (e.g. package.DoSomethingAction)
                    self.receive_timeout = 3

            self.parameters = Parameters()

    def __init__(self, name: str = 'ActionClientAnnotator', descriptor=Descriptor()):
        super().__init__(name=name,
                         ros_pkg_name=self.ros_pkg_name,
                         descriptor=descriptor)
        self._action_client = None
        self._last_goal = None
        self._last_result = None
        self._last_feedback = None
        self._result_is_novel = False  # TODO should this be a mutex or otherwise thread-safe var?
        self._waiting_for_result = False

    def setup(self, timeout):
        """
        Setup annotator to receive data from an action server.
        Delayed initialisation. For example ROS pub/sub, drivers, etc.
        """
        if self.descriptor.parameters.start_server:
            self._start_server()
        success = self._connect_to_server(timeout=timeout)
        return success

    def update(self):
        """
        Receive data from action server and send new goal.
        Called every time the behavior is ticked.
        """
        if self._result_is_novel:
            message = "received new data from action server"
            self._result_is_novel = False
            self._waiting_for_result = False
            self.feedback_message = message
            self.rk_logger.info(message)
            self.rk_logger.debug(f"received data: {type(self._last_result)}")
            return py_trees.Status.SUCCESS
        else:
            if self._waiting_for_result:
                message = "waiting for new data from action server..."
                self.feedback_message = message
                self.rk_logger.info(message)
                return py_trees.Status.RUNNING
            else:
                message = "sent new goal, waiting for new data from action server..."
                goal_msg = self._create_goal_msg()
                self._action_client.send_goal(
                    goal_msg,
                    feedback_cb=self._feedback_callback,
                    done_cb=self._get_result_callback)
                self._last_goal = goal_msg
                self._waiting_for_result = True
                self.feedback_message = message
                self.rk_logger.info(message)
                self.rk_logger.debug(f"sent goal: {type(self._last_goal)}")
                return py_trees.Status.RUNNING

    @abstractmethod
    def _create_goal_msg(self) -> Any:
        """
        Create a goal to send to the action server.
        Called in every update method call.
        """
        pass

    def _feedback_callback(self, feedback_msg):
        """
        Receive feedback from the action server.
        Called when feedback from the action server is received.
        """
        self._last_feedback = feedback_msg
        self.rk_logger.debug(f"received feedback: {self._last_feedback}")

    @abstractmethod
    def _process_result(self, goal, result):
        """
        Process the result received from the action server.
        Called when a result was received.
        """
        pass

    def _get_result_callback(self, status, result):
        """
        Get result from action server.
        Callback for receiving results.
        """
        self._last_result = result
        self._result_is_novel = True
        self.rk_logger.info(f"received result (status: {status}) of type {type(self._last_result)}")
        self._process_result(goal=self._last_goal, result=result)

    def _connect_to_server(self, timeout: int = 3):
        """
        Connect to the action server.
        Called in setup method call.
        """
        server_name = self.descriptor.parameters.server_name
        self._action_client = ActionClient(self,
            ns=server_name,
            ActionSpec=self.descriptor.parameters.action)
        self.rk_logger.info(f"connecting to action server '{server_name}'")
        success = self._action_client.wait_for_server(timeout=Duration(secs=timeout))
        assert success, f"connection timeout for action server '{server_name}'"
        self.rk_logger.info(f"connected to action server '{server_name}'")
        return success

    def _start_server(self):
        action_server_name = self.descriptor.parameters.server_name
        self.rk_logger.info(f"starting ros action server '{action_server_name}'...")
        module_loader = ModuleLoader()
        action_server = module_loader.load_action_server(
            ros_pkg_name=self.descriptor.parameters.server_ros_pkg,
            module_name=action_server_name)
        self.rk_logger.info(f"started ros action server '{action_server_name}'")

'''ROS1 TO ROS2 
In ROS2, the creation of a publisher is a bit different. Instead of using a function, you use a method of the node object to create a publisher. 
The arguments are the same: the topic name, the message type, and the queue size.

 Instead of using the actionlib.SimpleActionClient class, you use the ActionClient class.
 
 The setup method in the ROS2 version has three parameters (timeout, node, visitor) 
 
 '''