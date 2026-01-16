import py_trees
import pytest

import robokudo.cas
import robokudo.types.annotation
import robokudo.types.tf
import robokudo.utils
import robokudo.utils.annotator_helper
import robokudo.utils.file_loader


@pytest.fixture(scope=u'module')
def module_setup(request):
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass


class DummyBehaviour(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name)

    def update(self):
        return py_trees.common.Status.SUCCESS


class TestUtils(object):

    def test_find_going_upwards_type(self, function_setup):
        leaf_behaviour = DummyBehaviour("Behaviour")
        par = py_trees.composites.Parallel("Par", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par.add_child(leaf_behaviour)

        top_sequence = py_trees.composites.Sequence("TopSequence", memory=True)
        top_sequence.add_child(par)

        #
        # Test from the leaf
        #
        assert (robokudo.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.composites.Sequence)
                == top_sequence)
        assert (robokudo.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.composites.Parallel)
                == par)
        # There is no selector. This should return None.
        assert (robokudo.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.composites.Selector)
                is None)

        #
        # Test from the parallel
        #
        assert (robokudo.utils.tree.find_parent_of_type(par, py_trees.composites.Sequence)
                == top_sequence)
        # There is no selector. This should return None.
        assert (robokudo.utils.tree.find_parent_of_type(leaf_behaviour, py_trees.composites.Selector)
                is None)

    def test_find_children_with_name(self, function_setup):
        leaf_behaviour = DummyBehaviour("Behaviour")
        par = py_trees.composites.Parallel("Par", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par.add_child(leaf_behaviour)

        top_sequence = py_trees.composites.Sequence("TopSequence", memory=True)
        top_sequence.add_child(par)

        assert (robokudo.utils.tree.find_children_with_name(top_sequence, "Par") == par)
        assert (robokudo.utils.tree.find_children_with_name(top_sequence, "Behaviour") == leaf_behaviour)
        assert (robokudo.utils.tree.find_children_with_name(top_sequence, "NonExisting") is None)

        assert (robokudo.utils.tree.find_children_with_name(top_sequence, "Par", direct_descendants=True) == par)
        assert (robokudo.utils.tree.find_children_with_name(top_sequence, "Behaviour",
                                                            direct_descendants=True) is None)
        assert (robokudo.utils.tree.find_children_with_name(top_sequence, "NonExisting",
                                                            direct_descendants=True) is None)

    def test_scoped_list_tree(self, function_setup):
        leaf_behaviour = DummyBehaviour("Behaviour")
        par = py_trees.composites.Parallel("Par", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par.add_child(leaf_behaviour)

        top_sequence = py_trees.composites.Sequence("TopSequence", memory=True)
        top_sequence.add_child(par)
        assert (robokudo.utils.tree.get_scoped_list_of_names(leaf_behaviour, py_trees.composites.Sequence) ==
                [top_sequence.name, leaf_behaviour.name])

        assert (robokudo.utils.tree.get_scoped_name(leaf_behaviour, py_trees.composites.Sequence) ==
                "TopSequence/Behaviour")

    def test_scoped_list_tree_deeper(self, function_setup):
        leaf_behaviour = DummyBehaviour("Behaviour")
        par = py_trees.composites.Parallel("Par", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par.add_child(leaf_behaviour)

        mid_sequence = py_trees.composites.Sequence("MidSequence", memory=True)
        mid_sequence.add_child(par)

        top_sequence = py_trees.composites.Sequence("TopSequence", memory=True)
        top_sequence.add_child(mid_sequence)
        assert (robokudo.utils.tree.get_scoped_list_of_names(leaf_behaviour, py_trees.composites.Sequence) ==
                [top_sequence.name, mid_sequence.name, leaf_behaviour.name])

        assert (robokudo.utils.tree.get_scoped_name(leaf_behaviour, py_trees.composites.Sequence) ==
                "TopSequence/MidSequence/Behaviour")

    def test_scoped_list_single_behaviour(self, function_setup):
        leaf_behaviour = DummyBehaviour("Behaviour")
        assert (robokudo.utils.tree.get_scoped_list_of_names(leaf_behaviour, py_trees.composites.Sequence) ==
                [leaf_behaviour.name])

        assert (robokudo.utils.tree.get_scoped_name(leaf_behaviour, py_trees.composites.Sequence) ==
                "Behaviour")

    ######################
    # FileLoader         #
    ######################

    def test_file_loader_find_robokudo(self, function_setup):
        file_loader = robokudo.utils.file_loader.FileLoader()
        file_loader.get_ros_pkg_path("robokudo")

    def test_file_loader_non_existing_ros_package(self, function_setup):
        file_loader = robokudo.utils.file_loader.FileLoader()
        with pytest.raises(OSError):
            file_loader.get_ros_pkg_path("skdaopsi2098392183robokud0")

    def test_file_loader_find_file_in_robokudo(self, function_setup):
        file_loader = robokudo.utils.file_loader.FileLoader()
        file_loader.get_path_to_file_in_ros_package("robokudo", "package.xml")

    def test_file_loader_existing_file_in_non_existing_ros_package(self, function_setup):
        file_loader = robokudo.utils.file_loader.FileLoader()
        with pytest.raises(OSError):
            file_loader.get_path_to_file_in_ros_package("skdaopsi2098392183robokud0", "package.xml")

    def test_file_loader_non_existing_file_in_existing_ros_package(self, function_setup):
        file_loader = robokudo.utils.file_loader.FileLoader()
        with pytest.raises(OSError):
            file_loader.get_path_to_file_in_ros_package("robokudo", "skdaopsi2098392183robokud0.xml")
