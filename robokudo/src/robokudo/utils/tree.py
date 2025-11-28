import typing
import uuid
from typing import Optional
import rclpy
import py_trees
import py_trees_ros.trees
from py_trees.behaviour import Behaviour
from py_trees.composites import Composite




def behavior_iterate_except_type(tree: Behaviour, child_type, direct_descendants=False, include_tree=False):
    """Generator similar to Behavior.iterate(). But this one doesn't traverse
    nodes of a specific type. It also traverses in a post-order manner like Behavior.iterate().
    @param include_tree will control if you want to include 'tree' itself in the enumeration,
    like it is done in Behavior.iterate()"""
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


def find_parent_of_type(behaviour: Behaviour, parent_type) -> Optional[Behaviour]:
    """Traverse the given behaviour up until we either hit the top of the tree or find a node of type parent_type.
    :return: return the first parent with type == parent_type. None otherwise"""
    current_parent = behaviour.parent
    while current_parent is not None:
        if type(current_parent) == parent_type:
            return current_parent
        else:
            current_parent = current_parent.parent
    return None


def find_children_with_name(composite: Composite, name: str, direct_descendants=False) -> \
        Optional[Behaviour]:
    """Iterate() the given composite over its children and return the first child
    with child.name == name.
    :return: Found child or None"""

    for child in composite.iterate(direct_descendants=direct_descendants):
        if child.name == name:
            return child
    return None


def get_scoped_list_of_names(behaviour: Behaviour, scoping_behaviour_type) -> list:
    """This method can generate behaviour names which represent the structure of the tree.
    For that, we can prefix (or scope) the name of the input behaviour with a scoping behaviour parent.
    Imagine a tree like this:
      Sequence ("Z")
       |
      Sequence ("Y")
       |
      Behaviour ("B")
      
    Then get_scoped_list(b,Sequence) would return a list of the instances [B,Y,Z]
    
    :return: The scoped name like described above"""
    current_parent = behaviour.parent
    list_of_names = [behaviour.name]

    while current_parent is not None:
        if type(current_parent) == scoping_behaviour_type:
            list_of_names.append(current_parent.name)
        current_parent = current_parent.parent

    list_of_names.reverse()

    return list_of_names


def get_scoped_name(behaviour: Behaviour, scoping_behaviour_type, delimiter="/") -> str:
    return delimiter.join(get_scoped_list_of_names(behaviour, scoping_behaviour_type))


def setup_with_descendants_rk(tree: py_trees_ros.trees.BehaviourTree, setup_timeout=0):
    """
    Call setup(0) on all children of tree.root
    :param tree: A py_trees_ros.trees.BehaviourTree which already constains all trees that should be setup'ed
    during startup.
    :param setup_timeout: Timeout value that is passed to the setup of each child.
    """
    return setup_with_descendants_on_behavior(tree.root)


def setup_with_descendants_on_behavior(tree: Behaviour, setup_timeout=0):
    """
    Call setup(0) on all children of tree
    :param tree: A Behaviour, which might also be a composition
    :param setup_timeout: Timeout value that is passed to the setup of each child.
    """
    for child in tree.children:
        for node in child.iterate():
            node.setup(timeout=setup_timeout,node=None,visitor=None)
    tree.setup(timeout=setup_timeout,node=None,visitor=None)


def fix_parent_relationship_of_childs(behavior: Behaviour):
    """
    Iterate top-down over this tree and reset the parent relationship for all childs.
    This may be required if you dynamically assign the same instance of a Behavior Tree node
    into different parts of the BT or also have the same instance in multiple individual Behavior Trees.

    :param behavior: The behavior to start with. This is typically the root node of the tree you need to "repair"
    """
    for child in behavior.children:
        child.parent = behavior
        fix_parent_relationship_of_childs(child)


def find_root(behavior: Behaviour) -> Optional[Behaviour]:
    """
    Find the root of this behavior tree

    :param behavior:
    :return: A py_trees.Behaviour or None
    """
    current_parent = behavior.parent
    previous_node = behavior

    while current_parent is not None:
        previous_node = current_parent
        current_parent = current_parent.parent

    return previous_node

def add_child_to_parent(parent: Composite, child: Behaviour) -> uuid.UUID:
    """
    Add a child. In contrast to the standard add_child method of py_trees,
    this version does not check if the parent is already set.
    This is currently required in dynamic PPT selection during runtime,
    where subtrees are (re-)introduces based on runtime queries.

    Args:
        parent: the composite node to add child to
        child: child to add

    Raises:
        TypeError: if the child is not an instance of :class:`~py_trees.behaviour.Behaviour`

    Returns:
        unique id of the child
    """
    if not isinstance(child, Behaviour):
        raise TypeError(
            "children must be behaviours, but you passed in {}".format(type(child))
        )
    parent.children.append(child)
    child.parent = parent
    return child.id

def add_children_to_parent(parent: Composite, children: typing.List[Behaviour]) -> Behaviour:
    """
    Append a list of children to the current list.

    Args:
        parent: the composite node to add child to
        children ([:class:`~py_trees.behaviour.Behaviour`]): list of children to add
    """
    for child in children:
        add_child_to_parent(parent, child)
    return parent
