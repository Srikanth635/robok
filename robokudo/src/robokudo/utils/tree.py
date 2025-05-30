"""Behavior tree utilities for RoboKudo.

This module provides helper functions for working with py_trees behavior trees.
It supports:

* Traversing trees while excluding certain node types
* Finding nodes by type or name
* Setting up trees and their descendants
* Managing parent-child relationships
* Generating scoped names for behaviors

Dependencies:

* py_trees for behavior tree functionality
* py_trees_ros for ROS integration
"""

from typing import Optional

import py_trees
import py_trees_ros.trees


def behavior_iterate_except_type(tree: py_trees.Behaviour, child_type, direct_descendants=False, include_tree=False):
    """Iterate over tree nodes excluding specified type.

    Similar to Behavior.iterate() but skips nodes of a given type.
    Traverses in post-order like Behavior.iterate().

    :param tree: Root behavior to start iteration from
    :type tree: py_trees.Behaviour
    :param child_type: Node type to exclude from iteration
    :type child_type: type
    :param direct_descendants: Only iterate over direct children, defaults to False
    :type direct_descendants: bool, optional
    :param include_tree: Include root node in iteration, defaults to False
    :type include_tree: bool, optional
    :return: Generator yielding behavior nodes
    :rtype: Iterator[py_trees.Behaviour]
    """
    for child in tree.children:
        if isinstance(child, child_type):
            continue

        if not direct_descendants:
            for node in behavior_iterate_except_type(child, child_type, direct_descendants, True):
                yield node
        else:
            yield child

    if include_tree:
        yield tree


def find_parent_of_type(behaviour: py_trees.Behaviour, parent_type) -> Optional[py_trees.Behaviour]:
    """Find first ancestor of specified type.

    Traverses up the tree until finding a node of the given type.

    :param behaviour: Starting behavior node
    :type behaviour: py_trees.Behaviour
    :param parent_type: Type of parent to find
    :type parent_type: type
    :return: First parent of specified type, or None if not found
    :rtype: Optional[py_trees.Behaviour]
    """
    current_parent = behaviour.parent
    while current_parent is not None:
        if type(current_parent) == parent_type:
            return current_parent
        else:
            current_parent = current_parent.parent
    return None


def find_children_with_name(composite: py_trees.Composite, name: str, direct_descendants=False) -> \
        Optional[py_trees.Behaviour]:
    """Find first child with matching name.

    :param composite: Parent node to search in
    :type composite: py_trees.Composite
    :param name: Name to search for
    :type name: str
    :param direct_descendants: Only search direct children, defaults to False
    :type direct_descendants: bool, optional
    :return: First child with matching name, or None if not found
    :rtype: Optional[py_trees.Behaviour]
    """
    for child in composite.iterate(direct_descendants=direct_descendants):
        if child.name == name:
            return child
    return None


def get_scoped_list_of_names(behaviour: py_trees.Behaviour, scoping_behaviour_type) -> list:
    """Get list of ancestor names up to scoping type.

    Creates a list of behavior names representing the tree structure.
    Prefixes the input behavior's name with names of ancestors of the scoping type.

    Example tree structure::

        Sequence ("Z")
         |
        Sequence ("Y")
         |
        Behaviour ("B")

    ``get_scoped_list(b,Sequence)`` returns ``["B","Y","Z"]``

    :param behaviour: Starting behavior node
    :type behaviour: py_trees.Behaviour
    :param scoping_behaviour_type: Type of ancestors to include
    :type scoping_behaviour_type: type
    :return: List of behavior names from root to leaf
    :rtype: list[str]
    """
    current_parent = behaviour.parent
    list_of_names = [behaviour.name]

    while current_parent is not None:
        if type(current_parent) == scoping_behaviour_type:
            list_of_names.append(current_parent.name)
        current_parent = current_parent.parent

    list_of_names.reverse()

    return list_of_names


def get_scoped_name(behaviour: py_trees.Behaviour, scoping_behaviour_type, delimiter="/") -> str:
    """Get scoped name string for behavior.

    Joins ancestor names with delimiter to create a scoped name.

    :param behaviour: Starting behavior node
    :type behaviour: py_trees.Behaviour
    :param scoping_behaviour_type: Type of ancestors to include
    :type scoping_behaviour_type: type
    :param delimiter: String to join names with, defaults to "/"
    :type delimiter: str, optional
    :return: Delimited string of ancestor names
    :rtype: str
    """
    return delimiter.join(get_scoped_list_of_names(behaviour, scoping_behaviour_type))


def setup_with_descendants_rk(tree: py_trees_ros.trees.BehaviourTree, setup_timeout=0):
    """Set up ROS behavior tree and all descendants.

    :param tree: ROS behavior tree to set up
    :type tree: py_trees_ros.trees.BehaviourTree
    :param setup_timeout: Setup timeout in seconds, defaults to 0
    :type setup_timeout: float, optional
    :return: Result of setup operation
    :rtype: bool
    """
    return setup_with_descendants_on_behavior(tree.root)


def setup_with_descendants_on_behavior(tree: py_trees.Behaviour, setup_timeout=0):
    """Set up behavior tree node and all descendants.

    :param tree: Root behavior node to set up
    :type tree: py_trees.Behaviour
    :param setup_timeout: Setup timeout in seconds, defaults to 0
    :type setup_timeout: float, optional
    """
    for child in tree.children:
        for node in child.iterate():
            node.setup(setup_timeout)
    tree.setup(setup_timeout)


def fix_parent_relationship_of_childs(behavior: py_trees.behaviour.Behaviour):
    """Fix parent references in behavior tree.

    Iterates top-down and resets parent relationships.
    Useful when reusing behavior nodes in different trees.

    :param behavior: Root behavior to start fixing from
    :type behavior: py_trees.behaviour.Behaviour
    """
    for child in behavior.children:
        child.parent = behavior
        fix_parent_relationship_of_childs(child)


def find_root(behavior: py_trees.Behaviour) -> Optional[py_trees.Behaviour]:
    """Find root node of behavior tree.

    :param behavior: Starting behavior node
    :type behavior: py_trees.Behaviour
    :return: Root node of tree, or None if not found
    :rtype: Optional[py_trees.Behaviour]
    """
    current_parent = behavior.parent
    previous_node = behavior

    while current_parent is not None:
        previous_node = current_parent
        current_parent = current_parent.parent

    return previous_node
