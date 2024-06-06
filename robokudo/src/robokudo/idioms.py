import rclpy
from rclpy.node import Node
import py_trees_ros
import py_trees
from py_trees.behaviour import Behaviour

import robokudo.behaviours.clear_errors
import robokudo.annotators.outputs


def pipeline_init() -> Behaviour:
    seq = py_trees.composites.Sequence(name="Initialization Sequence", memory=False)
    seq.add_children([
        robokudo.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo.behaviours.clear_errors.ClearErrors()])

    return seq



class PipelineInitNode(Node):
    def __init__(self):
        super().__init__('pipeline_init_node')
        self.tree = py_trees_ros.trees.BehaviourTree(pipeline_init())

    def spin(self):
        while rclpy.ok():
            self.tree.tick_once()
            rclpy.spin_once(self)


def main(args=None):
    rclpy.init(args=args)
    node = PipelineInitNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        node.spin()
    except KeyboardInterrupt:
        pass
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


