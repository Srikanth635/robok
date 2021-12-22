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
