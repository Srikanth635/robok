import py_trees
from py_trees import BehaviourTree

import robokudo_bt.annotators.core
from robokudo_bt.gui_manager import GUIManager


# Initialize the given PyTree Behaviors in a tree and set up all the other relevant data structures
def grow_tree(tree: py_trees.Behaviour):
    blackboard = py_trees.blackboard.Blackboard()
    # annotator_outputs = robokudo_bt.annotators.core.AnnotatorOutputs()
    # blackboard.set("annotator_outputs", annotator_outputs)
    root = py_trees.composites.Parallel("RootNodeWithGUI")
    root.add_child(GUIManager("GUIManager"))
    root.add_child(tree)
    root.setup(0)

    behavior_tree = BehaviourTree(root)

    return behavior_tree
