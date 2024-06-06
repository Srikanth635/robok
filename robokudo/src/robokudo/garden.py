import functools
import py_trees
import py_trees_ros_interfaces
import py_trees_ros.trees
import py_trees.decorators

import robokudo.annotators.core
import robokudo.annotators.outputs
from robokudo.vis.visualizer_manager import VisualizationManager

import rclpy
from rclpy.node import Node
from py_trees.behaviour import Behaviour

class MyBehaviorTreeNode(Node):
    def __init__(self, name):
        super().__init__(name)
        # Additional node initialization if necessary

def grow_tree(tree: Behaviour, include_gui: bool = True, run_once: bool = False):
    # Initialize ROS 2
    rclpy.init(args=None)
    node = MyBehaviorTreeNode("behavior_tree_node")

    blackboard = py_trees.blackboard.Blackboard()
    annotator_output_pipeline_map_visualized = robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap()
    annotator_output_pipeline_map_buffer = robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap()
    blackboard.set("annotator_output_pipeline_map_visualized", annotator_output_pipeline_map_visualized)
    blackboard.set("annotator_output_pipeline_map_buffer", annotator_output_pipeline_map_buffer)
    blackboard.set("pipeline_trigger", False)

    # In unit tests we would like to parametrize a behaviour tree and check a single-shot of that pipeline for errors
    if run_once:
        new_tree = py_trees.decorators.OneShot(tree)
        tree = new_tree

    if include_gui:
        policy = py_trees.common.ParallelPolicy.SuccessOnAll()
        root = py_trees.composites.Parallel("RootNodeWithGUI", policy=policy)
        root.add_child(VisualizationManager("VisManager"))
        root.add_child(tree)
    else:
        root = tree

    behavior_tree = py_trees_ros.trees.BehaviourTree(root)

    # Set up the behavior tree with the node's executor
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    behavior_tree.setup(20)

    return behavior_tree

