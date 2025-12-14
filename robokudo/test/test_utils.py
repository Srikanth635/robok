import numpy
import numpy as np
import py_trees
import pytest

import robokudo.cas
import robokudo.utils
import robokudo.utils.file_loader
import robokudo.types.annotation
import robokudo.types.tf
from robokudo.utils.cv_helper import adjust_roi
import robokudo.utils.annotator_helper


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


@pytest.fixture
def image():
    return np.zeros((100, 100), dtype=np.uint8)  # Create a 100x100 black image


def test_adjust_roi_grow(image):
    roi = (40, 40, 20, 20)
    adjusted_roi = adjust_roi(image, roi, 10)

    assert adjusted_roi == (30, 30, 40, 40)


def test_adjust_roi_shrink(image):
    roi = (40, 40, 20, 20)
    adjusted_roi = adjust_roi(image, roi, -5)

    assert adjusted_roi == (45, 45, 10, 10)


def test_adjust_roi_shrink_to_minimum(image):
    roi = (40, 40, 20, 20)
    adjusted_roi = adjust_roi(image, roi, -15)

    assert adjusted_roi == (50, 50, 1, 1)


def test_adjust_roi_boundary_conditions_grow(image):
    roi = (40, 40, 20, 20)
    adjusted_roi = adjust_roi(image, roi, 60)

    assert adjusted_roi == (0, 0, 100, 100)


def test_adjust_roi_boundary_conditions_shrink(image):
    roi = (40, 40, 20, 20)
    adjusted_roi = adjust_roi(image, roi, -35)

    assert adjusted_roi == (50, 50, 1, 1)


def test_adjust_roi_no_change(image):
    roi = (40, 40, 20, 20)
    adjusted_roi = adjust_roi(image, roi, 0)

    assert adjusted_roi == roi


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

    def test_transform_helper(self, function_setup):
        cas = robokudo.cas.CAS()

        # Create a fake cam to world transform
        cam_to_world = robokudo.types.tf.StampedTransform()
        cam_to_world.child_frame = 'map'
        cam_to_world.frame = 'head_rgbd_sensor_rgb_frame'
        cam_to_world.rotation = [0.6586514783471038, -0.009324217076086938, 0.006825388323024484, -0.7523594241593126]
        cam_to_world.translation = [2.6818742474793744, 1.9778799779168073, 0.9607137539544703]
        cam_to_world.timestamp = None  # rospy.Time[1741809308248347990] would be an example value if needed

        cas.views[robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD] = cam_to_world

        pos = robokudo.types.annotation.PoseAnnotation()
        pos.source = "test"
        pos.translation.insert(0, 1)
        pos.translation.insert(1, 2)
        pos.translation.insert(2, 3)

        pos.rotation.insert(0, 0)
        pos.rotation.insert(1, 0)
        pos.rotation.insert(2, 0)
        pos.rotation.insert(3, 1)

        pose_in_world = robokudo.utils.annotator_helper.transform_pose_from_cam_to_world(cas, pos)
        pose_back = robokudo.utils.annotator_helper.transform_pose_from_world_to_cam(cas, pose_in_world)

        numpy.testing.assert_array_almost_equal(pos.translation, pose_back.translation)
        numpy.testing.assert_array_almost_equal(pos.rotation, pose_back.rotation)
