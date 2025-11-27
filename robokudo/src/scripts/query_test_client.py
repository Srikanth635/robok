import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException

from robokudo_msgs.action import Query
from robokudo_msgs.msg import ObjectDesignator
from rclpy.node import Node
import json
import array  # To handle array.array types


class PrettyResultPrinter:
    def pretty_print_result(self, result):
        """Converts the result into a pretty-printed JSON string."""
        result_dict = self.convert_ros_message_to_dict(result)
        return json.dumps(result_dict, indent=2)

    def convert_ros_message_to_dict(self, msg):
        """Recursively converts ROS messages to dictionaries."""
        # Debug output to understand what is being passed
        # self.get_logger().info(f"Converting message of type: {type(msg)}")

        if isinstance(msg, list):
            # Handle arrays or lists by converting them into standard Python lists
            return [self.convert_ros_message_to_dict(item) for item in msg]
        elif isinstance(msg, array.array):
            # Handle dictionaries recursively
            return self.convert_array_to_list(msg)
        elif isinstance(msg, dict):
            # Handle dictionaries recursively
            return {key: self.convert_ros_message_to_dict(value) for key, value in msg.items()}
        elif isinstance(msg, ObjectDesignator):
            # Convert ObjectDesignator to a dictionary
            return {
                'uid': msg.uid,
                'type': msg.type,
                'shape': self.convert_array_to_list(msg.shape),  # Convert array to list
                'shape_size': self.convert_array_to_list(msg.shape_size),  # Convert array to list
                'color': self.convert_array_to_list(msg.color),  # Convert array to list
                'location': msg.location,
                'size': msg.size,
                'pose': self.convert_array_to_list(msg.pose),  # Convert array to list
                'pose_source': self.convert_array_to_list(msg.pose_source),  # Convert array to list
                'attribute': msg.attribute,
                'description': msg.description
            }
        elif isinstance(msg, Query.Result):
            # Convert Query_Result to a dictionary
            return {
                'text_result': msg.text_result,
                'res': [self.convert_ros_message_to_dict(designator) for designator in msg.res],
                # Convert list of ObjectDesignator objects
                'numbers': self.convert_ros_message_to_dict(msg.numbers),  # Process numbers field
            }
        else:
            return msg  # Return primitive values (int, str, etc.) as they are

    def convert_array_to_list(self, array_field):
        """Convert ROS array fields to Python lists for JSON serialization."""
        if array_field is None:
            return []  # If the array field is None, return an empty list
        elif isinstance(array_field, array.array):  # Check if it's an array.array type
            # self.get_logger().info(f"Converting array.array to list: {array_field}")
            return list(array_field)  # Convert array.array to a regular Python list
        elif isinstance(array_field, list):  # Check if it's already a list
            # self.get_logger().info(f"Array is already a list: {array_field}")
            return array_field  # Return as-is if it's already a list
        elif hasattr(array_field, '__iter__'):  # Check if the array is iterable
            # self.get_logger().info(f"Converting iterable array: {array_field}")
            return list(array_field)  # Convert to list
        else:
            # self.get_logger().info(f"Non-iterable object: {array_field}")
            return array_field  # Return as-is if it's not iterable


class RoboKudoActionClient(Node):
    """
    Debug Action Client for the Query Action Server.
    Allows sending dynamic goals and handles feedback, result, and cancellation.
    """

    def __init__(self):
        super().__init__('robokudo_query_test_client')
        self._action_client = ActionClient(self, Query, '/robokudo/query')  # Connect to the action server
        self._goal_handle = None
        self._cancel_timer = None  # Re-enabled cancellation timer
        self.done = False  # Flag to indicate completion

    def send_goal(self, goal_type: str):
        """Waits for the action server and sends a dynamic goal."""
        self.get_logger().info("Waiting for action server...")
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action server not available!")
            return

        # Create and send a goal
        goal_msg = Query.Goal()
        goal_msg.obj.type = goal_type

        self.get_logger().info(f"Sending goal request with type: '{goal_type}'")
        send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """Handles the response from the action server regarding goal acceptance."""
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.get_logger().error("Goal rejected by the action server.")
            self.done = True
            return

        self.get_logger().info("Goal accepted by the action server.")

        # Scheduling of cancellation after 5 seconds
        self._cancel_timer = self.create_timer(3.0, self.cancel_goal)

        # Wait for the result
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        """Processes feedback messages from the action server."""
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Received feedback: {feedback.feedback}")

    def cancel_goal(self):
        """Sends a cancel request for the active goal."""
        if not self._goal_handle:
            self.get_logger().error("No active goal to cancel.")
            return

        self.get_logger().info("Sending cancel request...")
        cancel_future = self._goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self.cancel_done_callback)

        # Stop the cancel timer
        if self._cancel_timer:
            self._cancel_timer.cancel()

    def cancel_done_callback(self, future):
        """Handles the response from the action server regarding goal cancellation."""
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info("Goal cancellation accepted by the server.")
        else:
            self.get_logger().warning("Goal cancellation was not successful.")
        self.done = True
        self.get_logger().info("Shutting down after cancellation is accepted.")
        rclpy.shutdown()

    def result_callback(self, future):
        """Processes the result from the action server."""
        try:
            result = future.result().result
            # self.get_logger().info(f"Result received: {result}")
            prp = PrettyResultPrinter()
            pretty_result_str = prp.pretty_print_result(result)
            self.get_logger().info(f'Formatted Result: \n{pretty_result_str}')
        except Exception as e:
            self.get_logger().error(f"Error receiving result: {e}")
        finally:
            self.get_logger().info("Shutting down after receiving the result.")
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    action_client = RoboKudoActionClient()

    try:
        # Accept user input for the goal dynamically
        action_client.send_goal(goal_type="test")

        # Keep the node alive until the action is done
        while rclpy.ok() and not action_client.done:
            rclpy.spin_once(action_client, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        action_client.destroy_node()


if __name__ == '__main__':
    main()

# class RoboKudoActionClient(Node):
#     """This node can be used to send an empty query to RoboKudo and check the results.
#     Compared to ros2 action send_goal it will display feedback messages by default AND can preempt.
#
#     Also consider using:
#       ros2 action send_goal /robokudo/query robokudo_msgs/action/Query --feedback
#     on the CLI.
#     """
#
#     def __init__(self):
#         super().__init__('robokudo_query_test_client')
#         self._action_client = ActionClient(self, Query, '/robokudo/query')
#         self.send_preempt_on_feedback = "Count: 10"
#
#     def send_goal(self):
#         goal_msg = Query.Goal()
#         # Set any fields in the goal message if necessary
#
#         self.get_logger().info(f'Waiting for server')
#         self._action_client.wait_for_server()
#         self.get_logger().info(f'Server available')
#
#         self.get_logger().info(f'Sending goal: {goal_msg}')
#         self._action_client.send_goal_async(
#             goal_msg, feedback_callback=self.feedback_callback
#         ).add_done_callback(self.goal_response_callback)
#
#     def feedback_callback(self, feedback_msg):
#         feedback_str = feedback_msg.feedback.feedback
#         self.get_logger().info(f'Received feedback: {feedback_str}')
#
#         # Check if predefined feedback has been received that triggers us to cancel.
#         if self.send_preempt_on_feedback == feedback_str:
#             self.get_logger().info('Preempt feedback message received! Sending preemption message')
#             if hasattr(self, 'goal_handle'):
#                 self.goal_handle.cancel_goal_async()
#             else:
#                 self.get_logger().error('No goal handle!')
#
#     def goal_response_callback(self, future):
#         goal_handle = future.result()
#         if not goal_handle.accepted:
#             self.get_logger().info('Goal rejected :(')
#             return
#
#         self.get_logger().info('Goal accepted :)')
#         self.goal_handle = goal_handle
#
#         self._get_result_future = goal_handle.get_result_async()
#         self._get_result_future.add_done_callback(self.get_result_callback)
#
#     def get_result_callback(self, future):
#         result = future.result().result
#
#         # Pretty print the result using JSON with indentation
#         prp = PrettyResultPrinter()
#         pretty_result_str = prp.pretty_print_result(result)
#
#         # Log the formatted result
#         self.get_logger().info(f'Formatted Result: \n{pretty_result_str}')
#
#         rclpy.shutdown()
#
#
# def main(args=None):
#     rclpy.init(args=args)
#     action_client = RoboKudoActionClient()
#
#     action_client.send_goal()
#
#     rclpy.spin(action_client)
#
#
# if __name__ == '__main__':
#     main()
