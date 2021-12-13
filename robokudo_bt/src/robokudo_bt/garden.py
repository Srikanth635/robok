import functools

import py_trees
# from py_trees import BehaviourTree
import py_trees_ros.visitors
from py_trees_ros.trees import BehaviourTree

import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
from robokudo_bt.gui_manager import GUIManager


# Initialize the given PyTree Behaviors in a tree and set up all the other relevant data structures
def grow_tree(tree: py_trees.Behaviour):
    blackboard = py_trees.blackboard.Blackboard()
    annotator_output_pipeline_map_visualized = robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap()
    annotator_output_pipeline_map_buffer = robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap()
    blackboard.set("annotator_output_pipeline_map_visualized", annotator_output_pipeline_map_visualized)
    blackboard.set("annotator_output_pipeline_map_buffer", annotator_output_pipeline_map_buffer)
    blackboard.set("pipeline_trigger", False)
    root = py_trees.composites.Parallel("RootNodeWithGUI")
    root.add_child(GUIManager("GUIManager"))
    root.add_child(tree)

    behavior_tree = BehaviourTree(root)
    behavior_tree.setup(20)

    return behavior_tree
