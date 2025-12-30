import copy

import numpy as np
import open3d as o3d
import py_trees
import pytest

import robokudo.cas
import robokudo.types.annotation
import robokudo.types.tf
import robokudo.utils
import robokudo.utils.annotator_helper
import robokudo.utils.file_loader
from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.pipeline import Pipeline
from robokudo.types.scene import ObjectHypothesis
from robokudo.utils.cv_helper import adjust_roi


@pytest.fixture(scope=u'module')
def module_setup(request):
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass


@pytest.fixture()
def identity_cas() -> robokudo.cas.CAS:
    """Creates a CAS containing an identify cam to world transform."""
    cas = robokudo.cas.CAS()

    cam_to_world = robokudo.types.tf.StampedTransform()
    cam_to_world.child_frame = 'map'
    cam_to_world.frame = 'head_rgbd_sensor_rgb_frame'
    cam_to_world.rotation = [0.0, 0.0, 0.0, 1.0]
    cam_to_world.translation = [0.0, 0.0, 0.0]
    cam_to_world.timestamp = None  # rospy.Time[1741809308248347990] would be an example value if needed

    cas.views[robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD] = cam_to_world
    return cas


@pytest.fixture()
def cam_to_world_cas() -> robokudo.cas.CAS:
    """Creates a CAS containing a valid non-identity cam to world transform."""
    cas = robokudo.cas.CAS()

    # Create a fake cam to world transform
    cam_to_world = robokudo.types.tf.StampedTransform()
    cam_to_world.child_frame = 'map'
    cam_to_world.frame = 'head_rgbd_sensor_rgb_frame'
    cam_to_world.rotation = [0.6586514783471038, -0.009324217076086938, 0.006825388323024484, -0.7523594241593126]
    cam_to_world.translation = [2.6818742474793744, 1.9778799779168073, 0.9607137539544703]
    cam_to_world.timestamp = None  # rospy.Time[1741809308248347990] would be an example value if needed

    cas.views[robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD] = cam_to_world
    return cas


@pytest.fixture()
def annotator_in_pipeline() -> BaseAnnotator:
    root = Pipeline("Sequence")
    annotator = ImagePreprocessorAnnotator("1")
    root.add_child(annotator)
    return annotator


@pytest.fixture()
def kinect_intrinsics():
    cam_intrinsics = o3d.camera.PinholeCameraIntrinsic()
    cam_intrinsics.set_intrinsics(
        width=1024,
        height=1280,
        fx=1050.0,
        fy=1050.0,
        cx=639.5,
        cy=479.5
    )
    return cam_intrinsics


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

    def test_pose_transform_helper(self, function_setup, cam_to_world_cas):
        """Test pose transform round trip."""
        pos = robokudo.types.annotation.PoseAnnotation()
        pos.source = "test"
        pos.translation.insert(0, 1)
        pos.translation.insert(1, 2)
        pos.translation.insert(2, 3)

        pos.rotation.insert(0, 0)
        pos.rotation.insert(1, 0)
        pos.rotation.insert(2, 0)
        pos.rotation.insert(3, 1)

        pose_in_world = robokudo.utils.annotator_helper.transform_pose_from_cam_to_world(cam_to_world_cas, pos)
        pose_back = robokudo.utils.annotator_helper.transform_pose_from_world_to_cam(cam_to_world_cas, pose_in_world)

        np.testing.assert_array_almost_equal(pos.translation, pose_back.translation)
        np.testing.assert_array_almost_equal(pos.rotation, pose_back.rotation)

    def test_pose_transform_helper_identy_tf(self, function_setup, identity_cas):
        """Test pose transform with identity transform."""
        pos = robokudo.types.annotation.PoseAnnotation()
        pos.source = "test"
        pos.translation.insert(0, 1)
        pos.translation.insert(1, 2)
        pos.translation.insert(2, 3)

        pos.rotation.insert(0, 0)
        pos.rotation.insert(1, 0)
        pos.rotation.insert(2, 0)
        pos.rotation.insert(3, 1)

        pose_in_world = robokudo.utils.annotator_helper.transform_pose_from_cam_to_world(identity_cas, pos)

        np.testing.assert_array_almost_equal(pos.translation, pose_in_world.translation,
                                             err_msg="pose translation was modified during identity transform")
        np.testing.assert_array_almost_equal(pos.rotation, pose_in_world.rotation,
                                             err_msg="pose rotation was modified during identity transform")

        pose_in_cam = robokudo.utils.annotator_helper.transform_pose_from_world_to_cam(identity_cas, pos)

        np.testing.assert_array_almost_equal(pos.translation, pose_in_cam.translation,
                                             err_msg="pose translation was modified during identity transform")
        np.testing.assert_array_almost_equal(pos.rotation, pose_in_cam.rotation,
                                             err_msg="pose rotation was modified during identity transform")

    def test_cloud_transform_helper(self, function_setup, cam_to_world_cas):
        """Test cloud transform round trip."""
        x = np.linspace(-10, 10, 20)
        y = np.linspace(-10, 10, 20)
        z = np.linspace(-10, 10, 20)
        xx, yy, zz = np.meshgrid(x, y, z)
        points = np.vstack((xx.ravel(), yy.ravel(), zz.ravel())).T

        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points)

        cloud_in_world = robokudo.utils.annotator_helper.transform_cloud_from_cam_to_world(cam_to_world_cas, cloud)
        cloud_back = robokudo.utils.annotator_helper.transform_cloud_from_world_to_cam(cam_to_world_cas, cloud_in_world)

        dists = cloud.compute_point_cloud_distance(cloud_back)
        assert np.all(np.asarray(dists) < 1.0e-6)

    def test_cloud_transform_helper_identy_tf(self, function_setup, identity_cas):
        """Test cloud transform with identity transform."""
        points = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points)

        cloud_in_world = robokudo.utils.annotator_helper.transform_cloud_from_cam_to_world(identity_cas, cloud)

        dists_in_world = cloud.compute_point_cloud_distance(cloud_in_world)
        assert np.all(np.asarray(
            dists_in_world) < 1.0e-6), "transform_cloud_from_cam_to_world changed points in identify transform"

        cloud_in_cam = robokudo.utils.annotator_helper.transform_cloud_from_world_to_cam(identity_cas, cloud)

        dists_in_cam = cloud.compute_point_cloud_distance(cloud_in_cam)
        assert np.all(
            np.asarray(dists_in_cam) < 1.0e-6), "transform_cloud_from_world_to_cam changed points in identify transform"

    def test_get_cam_to_world_transform_matrix(self, function_setup, cam_to_world_cas):
        tf_matrix = robokudo.utils.annotator_helper.get_cam_to_world_transform_matrix(cam_to_world_cas)
        assert np.array_equal(tf_matrix, np.array([
            [0.999732946100316, -0.0020125282664391515, 0.023021429398708673, 2.6818742474793744],
            [-0.022553109179936744, 0.132263288290829, 0.9909580111371092, 1.9778799779168073],
            [-0.005039220961696124, -0.9912125767465192, 0.1321825780941852, 0.9607137539544703],
            [0.0, 0.0, 0.0, 1.0]
        ]))

    def test_get_cam_to_world_transform_matrix_identity_tf(self, function_setup, identity_cas):
        tf_matrix = robokudo.utils.annotator_helper.get_cam_to_world_transform_matrix(identity_cas)
        assert np.array_equal(tf_matrix, np.eye(4))

    def test_get_world_to_cam_transform_matrix(self, function_setup, cam_to_world_cas):
        tf_matrix = robokudo.utils.annotator_helper.get_world_to_cam_transform_matrix(cam_to_world_cas)
        assert np.array_equal(tf_matrix, np.linalg.inv(np.array([
            [0.999732946100316, -0.0020125282664391515, 0.023021429398708673, 2.6818742474793744],
            [-0.022553109179936744, 0.132263288290829, 0.9909580111371092, 1.9778799779168073],
            [-0.005039220961696124, -0.9912125767465192, 0.1321825780941852, 0.9607137539544703],
            [0.0, 0.0, 0.0, 1.0]
        ])))

    def test_get_world_to_cam_transform_matrix_identity_tf(self, function_setup, identity_cas):
        tf_matrix = robokudo.utils.annotator_helper.get_world_to_cam_transform_matrix(identity_cas)
        assert np.array_equal(tf_matrix, np.eye(4))

    def test_draw_bounding_boxes(self):
        img = np.zeros((100, 100, 3), dtype=np.uint8)

        oh = ObjectHypothesis()
        oh.roi.roi.pos.x = 10
        oh.roi.roi.pos.y = 10
        oh.roi.roi.width = 20
        oh.roi.roi.height = 20

        def text_function(oh): return "Test Label"

        robokudo.utils.annotator_helper.draw_bounding_boxes_from_object_hypotheses(img, [oh], text_function)

        assert np.any(img[10, 10] != 0)  # Top-left corner of the box
        assert np.any(img[30, 10] != 0)  # Bottom-right corner of the box
        assert np.any(img[10, 30] != 0)  # Top-right corner of the box
        assert np.any(img[30, 30] != 0)  # Bottom-right corner of the box

        text_roi = img[0:9, 10:30]  # Text area
        assert np.any(text_roi != 0)

    def test_draw_bounding_boxes_empty_list(self):
        img = np.zeros((100, 100, 3), dtype=np.uint8)
        img_copy = img.copy()
        robokudo.utils.annotator_helper.draw_bounding_boxes_from_object_hypotheses(img, [], lambda oh: "Test")
        assert np.array_equal(img, img_copy)

    def test_draw_bounding_boxes_invalid_objects(self):
        img = np.zeros((100, 100, 3), dtype=np.uint8)
        img_copy = img.copy()
        invalid_oh = "Not an ObjectHypothesis"
        robokudo.utils.annotator_helper.draw_bounding_boxes_from_object_hypotheses(img, [invalid_oh], lambda oh: "Test")
        assert np.array_equal(img, img_copy)

    def test_scale_cam_intrinsics(self, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height

        scales = [
            (1, 1),  # No scaling
            (2, 2),  # Upscaling
            (0.5, 0.5),  # Downscaling
            (3, 2)  # Non-uniform scaling
        ]

        for (scalex, scaley) in scales:
            cas.views[robokudo.cas.CASViews.COLOR2DEPTH_RATIO] = (scalex, scaley)

            annotator_in_pipeline.cam_intrinsics = copy.deepcopy(kinect_intrinsics)

            robokudo.utils.annotator_helper.scale_cam_intrinsics(annotator_in_pipeline)
            assert annotator_in_pipeline.cam_intrinsics.width == int(
                width * scalex), f"Width should be scaled to {scalex}"
            assert annotator_in_pipeline.cam_intrinsics.height == int(
                height * scaley), f"Height should be scaled to {scaley}"

            scaled_matrix = copy.deepcopy(kinect_intrinsics.intrinsic_matrix)
            scaled_matrix[0, [0, 2]] *= scalex
            scaled_matrix[1, [1, 2]] *= scaley
            assert np.array_equal(annotator_in_pipeline.cam_intrinsics.intrinsic_matrix,
                                  scaled_matrix), f"Intrinsics should be scaled to {scalex}, {scaley}"

    def test_get_color_image(self, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height

        cas.views[robokudo.cas.CASViews.COLOR_IMAGE] = np.zeros((height, width, 3), dtype=np.uint8)

        scales = [
            (1, 1),  # No scaling
            (2, 2),  # Upscaling
            (0.5, 0.5),  # Downscaling
            (3, 2),  # Non-uniform scaling
            (2, 3)  # Non-uniform scaling
        ]

        for (scalex, scaley) in scales:
            cas.views[robokudo.cas.CASViews.COLOR2DEPTH_RATIO] = (scalex, scaley)

            annotator_in_pipeline.cam_intrinsics = copy.deepcopy(kinect_intrinsics)

            image = robokudo.utils.annotator_helper.get_color_image(annotator_in_pipeline)
            assert image.shape[:2] == (height * scaley, width * scalex), f"Image should be scaled to {scalex}, {scaley}"

    def test_get_color_image_no_depth(self, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = False
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height
        image = np.zeros((height, width, 3), dtype=np.uint8)

        cas.views[robokudo.cas.CASViews.COLOR_IMAGE] = image

        resized_image = robokudo.utils.annotator_helper.get_color_image(annotator_in_pipeline)

        assert np.array_equal(image, resized_image)

    def test_resize_mask(self, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height

        scales = [
            (1, 1),  # No scaling
            (2, 2),  # Upscaling
            (0.5, 0.5),  # Downscaling
            (3, 2),  # Non-uniform scaling
            (2, 3)  # Non-uniform scaling
        ]

        for (scalex, scaley) in scales:
            cas.views[robokudo.cas.CASViews.COLOR2DEPTH_RATIO] = (scalex, scaley)
            mask = np.zeros((int(height * scaley), int(width * scalex), 3), dtype=np.uint8)
            mask = robokudo.utils.annotator_helper.resize_mask(annotator_in_pipeline, mask)
            assert mask.shape[:2] == (1280, 1024), f"Mask should be rescaled by scalex={scalex}, scaley={scaley}"

    def test_resize_mask_no_depth(self, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = False
        width, height = kinect_intrinsics.width, kinect_intrinsics.height
        mask = np.zeros((height, width, 3), dtype=np.uint8)

        resized_mask = robokudo.utils.annotator_helper.resize_mask(annotator_in_pipeline, mask)

        assert np.array_equal(mask, resized_mask)
