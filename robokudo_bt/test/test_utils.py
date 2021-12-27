import py_trees
import pytest
from robokudo_bt.pipeline import Pipeline
from robokudo_bt.annotators.core import BaseAnnotator
import robokudo_bt.utils


@pytest.fixture(scope=u'module')
def module_setup(request):
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass


class TestUtils(object):
    def test_find_going_upwards_type(self, function_setup):
        leaf_behaviour = py_trees.Behaviour("Behaviour")
        par = py_trees.composites.Parallel("Par")
        par.add_child(leaf_behaviour)

        top_sequence = py_trees.Sequence("TopSequence")
        top_sequence.add_child(par)

        #
        # Test from the leaf
        #
        assert (robokudo_bt.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.Sequence)
                == top_sequence)
        assert (robokudo_bt.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.composites.Parallel)
                == par)
        # There is no selector. This should return None.
        assert (robokudo_bt.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.Selector)
                is None)

        #
        # Test from the parallel
        #
        assert (robokudo_bt.utils.tree.find_parent_of_type(par, py_trees.Sequence)
                == top_sequence)
        # There is no selector. This should return None.
        assert (robokudo_bt.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.Selector)
                is None)

    def test_find_children_with_name(self, function_setup):
        leaf_behaviour = py_trees.Behaviour("Behaviour")
        par = py_trees.composites.Parallel("Par")
        par.add_child(leaf_behaviour)

        top_sequence = py_trees.Sequence("TopSequence")
        top_sequence.add_child(par)

        assert (robokudo_bt.utils.tree.find_children_with_name(top_sequence, "Par") == par)
        assert (robokudo_bt.utils.tree.find_children_with_name(top_sequence, "Behaviour") == leaf_behaviour)
        assert (robokudo_bt.utils.tree.find_children_with_name(top_sequence, "NonExisting") is None)

        assert (robokudo_bt.utils.tree.find_children_with_name(top_sequence, "Par", direct_descendants=True) == par)
        assert (robokudo_bt.utils.tree.find_children_with_name(top_sequence, "Behaviour", direct_descendants=True) is None)
        assert (robokudo_bt.utils.tree.find_children_with_name(top_sequence, "NonExisting", direct_descendants=True) is None)
