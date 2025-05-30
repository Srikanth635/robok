"""Core annotator classes for RoboKudo.

This module provides base classes for implementing annotators in RoboKudo.

:Classes:
    * BaseAnnotator - Core functionality for CAS access, tree structure, and GUI result handling
    * ThreadedAnnotator - Extends BaseAnnotator for long-running operations that should not block the main thread

:Features:
    * Common Analysis Structure (CAS) access
    * Tree structure navigation 
    * GUI result handling
    * Thread-safe operation
    * Variable publishing
    * Action client integration
"""
import logging
import threading
import time
from abc import abstractmethod
from collections import defaultdict
from typing import Optional, Any
from concurrent.futures import Future
import time

import actionlib
import py_trees
import rospy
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
    """Base class for all RoboKudo annotators.
    
    This class provides core functionality for CAS access, tree structure navigation,
    and GUI result handling. It serves as the foundation for implementing annotators
    in the RoboKudo framework.

    :param name: Name of the annotator instance, defaults to "Annotator"
    :type name: str, optional
    :param descriptor: Configuration descriptor for the annotator, defaults to Descriptor()
    :type descriptor: BaseAnnotator.Descriptor, optional
    :param ros_pkg_name: Name of the ROS package, defaults to robokudo.defs.PACKAGE_NAME
    :type ros_pkg_name: str, optional
    """

    class Descriptor:
        """Configuration descriptor for annotator parameters and capabilities.
        
        This class defines the structure for specifying annotator parameters
        and capabilities. It provides access to global parameters through
        the Parameters class.
        """

        class Parameters:
            """Container for annotator parameters.
            
            This class provides access to both annotator-specific and global
            parameters. Global parameters are accessed through the global_
            prefix.
            """
            None

        class Capabilities:
            """Defines the input and output capabilities of an annotator.
            
            :ivar inputs: Input types accepted by the annotator
            :ivar outputs: Output types produced by the annotator
            """
            def __init__(self):
                """Initialize capabilities with empty input/output definitions."""
                self.inputs = None
                self.outputs = None

        def __init__(self):
            """Initialize the descriptor with parameters and capabilities."""
            param_class = self.Parameters

            # overwrite __getattr__ in current 'Parameters' class
            def get_attr_with_predefined_parameters(self, name):
                """Custom attribute getter for accessing global parameters.
                
                :param name: Name of the parameter to access
                :type name: str
                :return: Value of the global parameter
                :raises AttributeError: If parameter name is unknown
                """
                if name.startswith("global_"):
                    return getattr(robokudo.annotator_parameters.AnnotatorPredefinedParameters, name)
                else:
                    raise AttributeError(f"Unknown parameter with name <{name}>.")

            param_class.__getattr__ = get_attr_with_predefined_parameters

            self.parameters = param_class()
            self.capabilities = self.Capabilities()

    def __init__(self, name="Annotator", descriptor=Descriptor(),
                 ros_pkg_name: str = robokudo.defs.PACKAGE_NAME):
        """Initialize the BaseAnnotator.
        
        Performs minimal one-time initialization of the annotator.

        :param name: Name of the annotator instance
        :type name: str
        :param descriptor: Configuration descriptor
        :type descriptor: BaseAnnotator.Descriptor
        :param ros_pkg_name: Name of the ROS package
        :type ros_pkg_name: str
        """
        super().__init__(name)
        self.rk_logger = logging.getLogger(ros_pkg_name)

        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        # self.rk_logger.debug("%s" % (get_line_context(self)))
        self.descriptor = descriptor

    def setup(self, timeout):
        """Perform delayed initialization.
        
        This method is called for initialization tasks that require ROS
        to be running, such as setting up publishers/subscribers or drivers.

        :param timeout: Maximum time to wait for initialization
        :type timeout: float
        :return: True if setup was successful, False otherwise
        :rtype: bool
        """
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """Initialize the annotator state.
        
        Called when first tick is received and anytime status is not running.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

    def update(self):
        """Update the annotator state.
        
        Called every time the behavior is ticked.

        :return: Status of the behavior after update
        :rtype: py_trees.common.Status
        """
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """Handle annotator termination.
        
        Called whenever behavior switches to a non-RUNNING state.

        :param new_status: New status of the behavior (SUCCESS, FAILURE or INVALID)
        :type new_status: py_trees.common.Status
        """
        self.rk_logger.debug(
            "%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

    def key_callback(self, key):
        """Handle keyboard input events.
        
        :param key: Key code of the pressed key
        :type key: int
        """
        self.rk_logger.debug("%s.keyCallback() got %i" % (self.__class__.__name__, key))

    def mouse_callback(self, event, x, y, flags, param):
        """Handle mouse interaction events in the visualizer window.

        :param event: The event type (see cv2.EVENT_* constants)
        :type event: int
        :param x: The x coordinate of the mouse click
        :type x: int
        :param y: The y coordinate of the mouse click
        :type y: int
        :param flags: Flags passed by OpenCV
        :type flags: int
        :param param: Parameters passed by OpenCV
        :type param: Any
        """
        self.rk_logger.debug("%s.mouseCallback() got %i at (%i,%i)" % (self.__class__.__name__, event, x, y))

    def get_cas(self) -> Optional[robokudo.cas.CAS]:
        """Get the CAS from the parent RoboKudo pipeline.

        :return: The Common Analysis Structure (CAS) instance or None if not found
        :rtype: Optional[robokudo.cas.CAS]
        """
        return self.get_parent_pipeline().cas

    def get_parent_pipeline(self) -> Optional['robokudo.pipeline.Pipeline']:
        """Get the pipeline containing this annotator.

        :return: The parent pipeline instance or None if not found
        :rtype: Optional[robokudo.pipeline.Pipeline]
        """
        return robokudo.utils.tree.find_parent_of_type(self, robokudo.pipeline.Pipeline)

    def get_annotator_outputs(self) -> 'robokudo.annotators.outputs.AnnotatorOutputs':
        """Get the outputs container for all annotators in the current pipeline.

        :return: Container for all annotator outputs in the pipeline
        :rtype: robokudo.annotators.outputs.AnnotatorOutputs
        :raises AssertionError: If output container types are invalid
        """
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
        """Get the output structure for this specific annotator.

        Dynamically adds the annotator to the output structure if not already present.

        :return: Output structure for this annotator
        :rtype: robokudo.annotators.outputs.AnnotatorOutputStruct
        """
        annotator_outputs = self.get_annotator_outputs()
        # This check adds dynamically added annotators to the output struct that have
        # not been in the tree during the setup() of it.
        if self.name not in annotator_outputs.outputs:
            self.rk_logger.debug(f"Annotator {self.name} was not in AnnotatorOutput struct. Adding it now.")
            self.add_self_to_annotator_output_struct()
        return self.get_annotator_outputs().outputs[self.name]

    def add_self_to_annotator_output_struct(self):
        """Add this annotator to the output structure.

        Called when the annotator is not yet present in the output structure.
        """
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        annotator_output_pipeline_map_buffer.map[self.get_parent_pipeline().name].init_annotator(self.name)

    def get_class_name(self) -> str:
        """Get the class name of this annotator.

        Unlike self.name which can be customized, this always returns the actual class name.

        :return: The class name of this annotator
        :rtype: str
        """
        return type(self).__name__

    def get_data_from_analysis_scope(self, analysis_scope: list):
        """Look up data to analyze based on a list of Types or String constants.

        Retrieves data from the CAS based on specified types or CASView constants.
        Can be used to analyze data at different levels (Scene, ObjectHypothesis, etc.)
        based on the current perception task context.

        Example::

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

        :param analysis_scope: List of data types to target (CASView attributes or Annotation subclasses)
        :type analysis_scope: list
        :return: Dict mapping requested types to corresponding data
        :rtype: dict
        :raises ValueError: If result would be empty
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
        """Initialize the time recording dictionary for performance measurement."""
        if not hasattr(self, '__times'):
            setattr(self, '__times', defaultdict(list))

    def set_time_recording(self, value, func="update"):
        """Record timing information for a function.

        :param value: The timing value to record
        :type value: float
        :param func: The function name to associate with the timing, defaults to "update"
        :type func: str, optional
        """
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
        """Check if variables should be published based on descriptor settings.

        :return: True if variables should be published, False otherwise
        :rtype: bool
        """
        return hasattr(self.descriptor.parameters, "publish_variables") and \
               self.descriptor.parameters.publish_variables

    def setup_published_variables(self) -> None:
        """Set up ROS publishers for variables that need to be published."""
        if self.shall_publish_variables():
            # TODO Rewrite so that the pipeline name is also included and updated on-the-fly
            self.variable_publisher = rospy.Publisher(f'~{self.name}/published_variables', sensor_msgs.msg.JointState,
                                                      queue_size=10)
            self.published_variables = dict()

    def update_published_variable(self, name: str, value: float) -> None:
        """Store a value that shall be published whenever self.publish_variables() is called.

        :param name: Identifier of the variable
        :type name: str
        :param value: The actual value (must be a float)
        :type value: float
        """
        try:
            self.published_variables[name] = value
        except Exception as e:
            pass

    def setup_done_for_published_variables(self) -> bool:
        """Check if variable publishing setup is complete.

        :return: True if setup is complete, False otherwise
        :rtype: bool
        """
        return hasattr(self, "published_variables") and isinstance(self.published_variables, dict)

    def publish_variables(self) -> None:
        """Publish all collected variable updates at once.

        Use this function as a decorator (i.e. @robokudo.utils.decorators.publish_variables) on your update or
        compute method to automatically publish variables whenever the method is returning.

        This method will only work if you've set self.publish_variables = True in the Descriptor of your Annotator.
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
    """Worker class for executing functions asynchronously.

    This class provides a way to run functions in a separate thread and
    optionally execute a callback when the function completes.
    """

    def __init__(self, fn, args=()):
        """Initialize the worker.

        :param fn: The function to execute
        :type fn: callable
        :param args: Arguments to pass to the function, defaults to ()
        :type args: tuple, optional
        """
        self.future = Future()
        self._fn = fn
        self._args = args

    def start(self, callback=None):
        """Start executing the function in a separate thread.

        :param callback: Function to call when execution completes, defaults to None
        :type callback: callable, optional
        """
        self._callback = callback
        self.future.set_running_or_notify_cancel()
        thread = threading.Thread(target=self.run, args=())
        thread.start()
        return thread

    def run(self):
        """Execute the function and store its result in the future object."""
        try:
            self.future.set_result(self._fn(*self._args))
        except BaseException as e:
            self.future.set_exception(e)

        if (self._callback):
            self._callback(self.future.result())


class ThreadedAnnotator(BaseAnnotator):
    """Base class for annotators that perform long-running operations.

    This class extends BaseAnnotator to support operations that should not block
    the main thread. It provides functionality to run computations asynchronously
    and handle their results.
    """

    def __init__(self, name="ThreadedAnnotator", descriptor=BaseAnnotator.Descriptor()):
        """Initialize the ThreadedAnnotator.

        :param name: Name of the annotator instance, defaults to "ThreadedAnnotator"
        :type name: str, optional
        :param descriptor: Configuration descriptor, defaults to BaseAnnotator.Descriptor()
        :type descriptor: BaseAnnotator.Descriptor, optional
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.compute_worker = None
        self.compute_worker_started = False
        self.compute_worker_thread = None

    def initialise(self):
        """Initialize the annotator state.
        
        Called when first tick is received and anytime status is not running.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        self.compute_worker = Worker(self.compute)

    def update(self):
        """Update the annotator state.

        Manages the asynchronous computation and returns appropriate status:
        - RUNNING if computation is ongoing
        - SUCCESS/FAILURE based on computation result
        - INVALID if computation failed with an exception

        :return: Status of the behavior after update
        :rtype: py_trees.common.Status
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
            return py_trees.Status.SUCCESS

        return result

    def compute(self):
        """Perform the main computation of the annotator.

        This method should be overridden by subclasses to implement the actual
        computation logic.

        :return: True for success, False for failure, or a py_trees.common.Status
        :rtype: Union[bool, py_trees.common.Status]
        """
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s
        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)

    def terminate(self, new_status):
        """Handle annotator termination.

        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID

        :param new_status: New status of the behavior (SUCCESS, FAILURE or INVALID)
        :type new_status: py_trees.common.Status
        """
        # TODO Handle running thread?
        self.rk_logger.debug(
            "%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


@DeprecationWarning
class LegacyThreadedAnnotator(BaseAnnotator):
    """Legacy implementation of threaded annotator functionality.

    .. warning:: This class is deprecated and will be removed in a future version.
    """

    def __init__(self, name="LegacyThreadedAnnotator", descriptor=BaseAnnotator.Descriptor()):
        """Default construction. Minimal one-time init!"""
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.compute_thread = None
        self.compute_thread_started = None
        self.success_queue = None
        self.feedback_message_queue = None

    def initialise(self):
        """Called when first tick is received and anytime status is not running after."""
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        self.success_queue = Queue()
        self.feedback_message_queue = Queue()
        self.compute_thread = threading.Thread(target=self.compute,
                                               args=(
                                                   self.success_queue, self.feedback_message_queue))
        self.compute_thread_started = False
        self.feedback_message = ""

    def update(self):
        """Called every time the behavior is ticked."""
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
        """This method is doing the heavy lifting of the annotator, if it takes to long to run."""
        self.rk_logger.debug("%s.compute(): Start doing the heavy stuff" % self.__class__.__name__)
        time.sleep(0.5)  # in s
        self.rk_logger.debug("%s.compute(): Stop doing the heavy stuff" % self.__class__.__name__)

    def terminate(self, new_status):
        """Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID"""
        self.rk_logger.debug(
            "%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


class ActionClientAnnotator(BaseAnnotator):
    """Base class for annotators that interact with ROS action servers.

    This class provides functionality to work with ROS action servers, including
    connection management, goal sending, and result/feedback handling.
    """

    ros_pkg_name = robokudo.defs.PACKAGE_NAME

    class Descriptor(BaseAnnotator.Descriptor):
        """Configuration descriptor for action client annotators."""

        def __init__(self):
            """Initialize the descriptor with action client parameters."""
            class Parameters:
                """Parameters specific to action client annotators.

                :ivar server_name: The name of the topic of the targeted action server
                :ivar server_ros_pkg: The ROS package containing the action server
                :ivar start_server: Whether to start the server if not running
                :ivar action: The Action TYPE of the targeted Action Server (e.g. package.DoSomethingAction)
                :ivar receive_timeout: Timeout for receiving responses from server
                """
                def __init__(self):
                    self.server_name = None  # The name of the topic of the targeted action server
                    self.server_ros_pkg = None
                    self.start_server = False
                    self.action = None  # The Action TYPE of the targeted Action Server (e.g. package.DoSomethingAction)
                    self.receive_timeout = 3

            self.parameters = Parameters()

    def __init__(self, name: str = 'ActionClientAnnotator', descriptor=Descriptor()):
        """Initialize the action client annotator.

        :param name: Name of the annotator instance, defaults to 'ActionClientAnnotator'
        :type name: str, optional
        :param descriptor: Configuration descriptor, defaults to Descriptor()
        :type descriptor: ActionClientAnnotator.Descriptor, optional
        """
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
        """Setup annotator to receive data from an action server.
        Delayed initialisation. For example ROS pub/sub, drivers, etc.

        :param timeout: Maximum time to wait for setup completion
        :type timeout: float
        :return: True if setup was successful, False otherwise
        :rtype: bool
        """
        if self.descriptor.parameters.start_server:
            self._start_server()
        success = self._connect_to_server(timeout=timeout)
        return success

    def update(self):
        """Receive data from action server and send new goal.
        Called every time the behavior is ticked.

        :return: Status of the behavior after update
        :rtype: py_trees.common.Status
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
        """Create a goal to send to the action server.
        Called in every update method call.

        :return: The goal message to send
        :rtype: Any
        """
        pass

    def _feedback_callback(self, feedback_msg):
        """Receive feedback from the action server.
        Called when feedback from the action server is received.

        :param feedback_msg: Feedback message from the action server
        :type feedback_msg: Any
        """
        self._last_feedback = feedback_msg
        self.rk_logger.debug(f"received feedback: {self._last_feedback}")

    @abstractmethod
    def _process_result(self, goal, result):
        """Process the result received from the action server.
        Called when a result was received.

        :param goal: The original goal that was sent
        :type goal: Any
        :param result: The result received from the action server
        :type result: Any
        :return: True for success, False for failure, or a py_trees.common.Status
        :rtype: Union[bool, py_trees.common.Status]
        """
        pass

    def _get_result_callback(self, status, result):
        """Get result from action server.
        Callback for receiving results.

        :param status: The terminal status of the goal
        :type status: actionlib.GoalStatus
        :param result: The result from the action server
        :type result: Any
        """
        self._last_result = result
        self._result_is_novel = True
        self.rk_logger.info(f"received result (status: {status}) of type {type(self._last_result)}")
        self._process_result(goal=self._last_goal, result=result)

    def _connect_to_server(self, timeout: int = 3):
        """Connect to the action server.
        Called in setup method call.

        :param timeout: Maximum time to wait for connection, defaults to 3
        :type timeout: int, optional
        :return: True if connection successful, False otherwise
        :rtype: bool
        """
        server_name = self.descriptor.parameters.server_name
        self._action_client = actionlib.SimpleActionClient(
            ns=server_name,
            ActionSpec=self.descriptor.parameters.action)
        self.rk_logger.info(f"connecting to action server '{server_name}'")
        success = self._action_client.wait_for_server(timeout=rospy.Duration(secs=timeout))
        assert success, f"connection timeout for action server '{server_name}'"
        self.rk_logger.info(f"connected to action server '{server_name}'")
        return success

    def _start_server(self):
        """Start the action server if configured to do so."""
        action_server_name = self.descriptor.parameters.server_name
        self.rk_logger.info(f"starting ros action server '{action_server_name}'...")
        module_loader = ModuleLoader()
        action_server = module_loader.load_action_server(
            ros_pkg_name=self.descriptor.parameters.server_ros_pkg,
            module_name=action_server_name)
        self.rk_logger.info(f"started ros action server '{action_server_name}'")
