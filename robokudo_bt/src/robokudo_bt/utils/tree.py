import py_trees


def behavior_iterate_except_type(tree: py_trees.Behaviour, child_type, direct_descendants=False, include_tree=False):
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

def find_parent_of_type(behaviour: py_trees.Behaviour, parent_type):
    """Traverse the given behaviour up until we either hit the top of the tree or find a node of type parent_type.
    :return: return the first parent with type == parent_type. None otherwise"""
    current_parent = behaviour.parent
    while current_parent is not None:
        if type(current_parent) == parent_type:
            return current_parent
        else:
            current_parent = current_parent.parent
    return None

