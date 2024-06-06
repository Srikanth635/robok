import rclpy
from rclpy.node import Node
import py_trees.behaviour 
import robokudo.utils.error_handling

class ClearErrors(py_trees.behaviour.Behaviour):  
    """
    Clear the errors written on the blackboard
    """

    def __init__(self, name="ClearErrors"):
        super().__init__(name=name)

    def initialise(self):
        pass

    def update(self):
        robokudo.utils.error_handling.clear_blackboard_exception()
        return py_trees.Status.SUCCES

class ClearErrorsNode(Node):
    def __init__(self):
        super().__init__('clear_errors_node')
        self.clear_errors = ClearErrors()

    def run_behavior(self):
        self.clear_errors.tick_once()

def main(args=None):
    rclpy.init(args=args)
    clear_errors_node = ClearErrorsNode()
    rclpy.spin(clear_errors_node)
    clear_errors_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

