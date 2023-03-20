import functools

import py_trees
# from py_trees import BehaviourTree
import py_trees_ros.visitors
import py_trees.decorators
from py_trees_ros.trees import BehaviourTree

import robokudo.annotators.core
import robokudo.annotators.outputs
from robokudo.gui_manager import GUIManager
from robokudo.vis.visualizer_manager import VisualizationManager


# Initialize the given PyTree Behaviors in a tree and set up all the other relevant data structures
def grow_tree(tree: py_trees.Behaviour, include_gui: bool = True, run_once: bool = False):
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
        root = py_trees.composites.Parallel("RootNodeWithGUI")
        # root.add_child(GUIManager("GUIManager"))
        root.add_child(VisualizationManager("VisManager"))
        root.add_child(tree)

        behavior_tree = BehaviourTree(root)
    else:
        behavior_tree = BehaviourTree(tree)

    behavior_tree.setup(20)

    return behavior_tree
