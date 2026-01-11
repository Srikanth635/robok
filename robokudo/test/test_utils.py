import copy
import math

import geometry_msgs
import numpy as np
import open3d as o3d
import py_trees
import pytest
from cv2 import boundingRect
from scipy.spatial.transform import Rotation

import robokudo.cas
import robokudo.types.annotation
import robokudo.types.tf
import robokudo.utils
import robokudo.utils.annotator_helper
import robokudo.utils.file_loader
from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.pipeline import Pipeline
from robokudo.types.cv import ImageROI
from robokudo.types.scene import ObjectHypothesis
from robokudo.utils.cv_helper import adjust_roi, get_hsv_for_rgb_color, crop_image, get_hsv_for_bgr_color, \
    get_scaled_color_image_for_depth_image, get_scale_coordinates, draw_rectangle_around_center, clamp_bounding_rect, \
    sanity_checks_bounding_rects, adjust_image_roi, adjust_mask
from robokudo.utils.math_helper import does_line_intersect_sphere, intersection_point, distance, intersecting_spheres, \
    compute_line_intersection_point, compute_direction_vector_angle, intersecting_cuboids
from robokudo.utils.transform import get_pose_from_transform_matrix, get_transform_matrix_from_pose, \
    get_transform_matrix, get_transform_matrix_from_translation, get_transform_matrix_from_q, \
    get_quaternion_from_rotation_matrix, get_quaternion_from_transform_matrix, get_translation_from_transform_matrix, \
    get_rotation_from_transform_matrix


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

    ######################
    # Pose Transforms #
    ######################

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

    ######################
    # Cloud Transforms #
    ######################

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

    ######################
    # Transform Matrices #
    ######################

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

    @pytest.mark.parametrize("scale_factor", [
        (1, 1),  # No scaling
        (2, 2),  # Upscaling
        (0.5, 0.5),  # Downscaling
        (3, 2)  # Non-uniform scaling
    ])
    def test_scale_cam_intrinsics(self, scale_factor, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        width, height = kinect_intrinsics.width, kinect_intrinsics.height
        scalex, scaley = scale_factor

        cas = annotator_in_pipeline.get_cas()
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

    @pytest.mark.parametrize("scale_factor", [
        (1, 1),  # No scaling
        (2, 2),  # Upscaling
        (0.5, 0.5),  # Downscaling
        (3, 2),  # Non-uniform scaling
        (2, 3)  # Non-uniform scaling
    ])
    def test_get_color_image(self, scale_factor, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height
        scalex, scaley = scale_factor

        cas.views[robokudo.cas.CASViews.COLOR_IMAGE] = np.zeros((height, width, 3), dtype=np.uint8)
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

    @pytest.mark.parametrize("scale_factor", [
        (1, 1),  # No scaling
        (2, 2),  # Upscaling
        (0.5, 0.5),  # Downscaling
        (3, 2),  # Non-uniform scaling
        (2, 3)  # Non-uniform scaling
    ])
    def test_resize_mask(self, scale_factor, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height
        scalex, scaley = scale_factor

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

    @pytest.mark.parametrize(["image_dim_xy", "crop_xy", "crop_wh", "expected_yx_shape"], [
        # Crop exceeds image boundaries right and bottom
        ((256, 256), (0, 0), (257, 257), (256, 256)),
        # Image is same size as crop (valid)
        ((256, 256), (0, 0), (256, 256), (256, 256)),
        # Image is larger than crop (valid)
        ((256, 256), (128, 128), (64, 64), (64, 64)),
        # Crop exceeds image boundaries right
        ((256, 256), (128, 128), (256, 64), (64, 128)),
        # Crop exceeds image boundaries bottom
        ((256, 256), (128, 128), (64, 256), (128, 64)),
        # Crop exceeds image boundaries left
        ((256, 256), (-1, 128), (64, 256), (128, 63)),
        # Crop exceeds image boundaries top
        ((256, 256), (128, -1), (256, 64), (63, 128))
    ])
    def test_crop_image(self, image_dim_xy, crop_xy, crop_wh, expected_yx_shape):
        image = np.zeros((image_dim_xy[0], image_dim_xy[1], 3), np.uint8)
        cropped_image = crop_image(image.copy(), crop_xy, crop_wh)
        assert cropped_image.shape[:2] == expected_yx_shape

    @pytest.mark.parametrize("scale_factor", [
        (1, 1),  # No scaling
        (2, 2),  # Upscaling
        (0.5, 0.5),  # Downscaling
        (3, 2),  # Non-uniform scaling
        (2, 3)  # Non-uniform scaling
    ])
    def test_get_scaled_color_image_for_depth_image(self, scale_factor, annotator_in_pipeline, kinect_intrinsics):
        annotator_in_pipeline.descriptor.parameters.global_with_depth = True
        cas = annotator_in_pipeline.get_cas()
        width, height = kinect_intrinsics.width, kinect_intrinsics.height
        scalex, scaley = scale_factor

        image = np.zeros((height, width, 3), dtype=np.uint8)

        cas.views[robokudo.cas.CASViews.COLOR2DEPTH_RATIO] = (scalex, scaley)

        annotator_in_pipeline.cam_intrinsics = copy.deepcopy(kinect_intrinsics)

        scaled_image = get_scaled_color_image_for_depth_image(cas, image)
        assert scaled_image.shape[:2] == (height * scaley,
                                          width * scalex), f"Image should be scaled to {scalex}, {scaley}"

    @pytest.mark.parametrize("scale_factor", [
        (1, 1),  # No scaling
        (2, 2),  # Upscaling
        (0.5, 0.5),  # Downscaling
        (3, 2),  # Non-uniform scaling
        (2, 3)  # Non-uniform scaling
    ])
    def test_get_scale_coordinates(self, scale_factor):
        scalex, scaley = scale_factor
        coordinates = (512, 512)
        scaled_coordinates = get_scale_coordinates((scalex, scaley), coordinates)
        assert np.all(scaled_coordinates == (coordinates[0] * scalex, coordinates[
            1] * scaley)), f"Coordinates should be scaled to {scalex}, {scaley}"

    @pytest.mark.parametrize(["rgb", "hsv"], [
        # All cannels the same
        ((0, 0, 0), (0, 0, 0)),
        ((255, 255, 255), (0, 0, 255)),
        ((int(255 / 2), int(255 / 2), int(255 / 2)), (0, 0, int(255 / 2))),
        # Only red
        ((255, 0, 0), (0, 255, 255)),
        # Only green
        ((0, 255, 0), (85, 255, 255)),
        # Only blue
        ((0, 0, 255), (171, 255, 255))
    ])
    def test_get_hsv_for_rgb_color(self, rgb, hsv):
        hsv_from_rgb = get_hsv_for_rgb_color(rgb)
        assert np.all(hsv == hsv_from_rgb)

    @pytest.mark.parametrize(["bgr", "hsv"], [
        # All cannels the same
        ((0, 0, 0), (0, 0, 0)),
        ((255, 255, 255), (0, 0, 255)),
        ((int(255 / 2), int(255 / 2), int(255 / 2)), (0, 0, int(255 / 2))),
        # Only red
        ((0, 0, 255), (0, 255, 255)),
        # Only green
        ((0, 255, 0), (85, 255, 255)),
        # Only blue
        ((255, 0, 0), (171, 255, 255))
    ])
    def test_get_hsv_for_bgr_color(self, bgr, hsv):
        hsv_from_bgr = get_hsv_for_bgr_color(bgr)
        assert np.all(hsv == hsv_from_bgr)

    @pytest.mark.parametrize(["center", "size", "expected_points"], [
        # Entire image rectangle
        ((256, 256), (512, 512), (512 * 512)),
        # Rectangle larger than image
        ((256, 256), (513, 513), (512 * 512)),
        # Zero width rectangle
        ((256, 256), (0, 128), 0),
        # Zero height rectangle
        ((256, 256), (128, 0), 0),
        # Zero width and height rectangle
        ((256, 256), (0, 0), 0),
        # One width and height rectangle
        ((256, 256), (1, 1), 1),
        # Even width and height rectangle (center pixel has to be added)
        ((256, 256), (128, 128), (129 * 129)),
        # Even width and height rectangle (center pixel possible)
        ((256, 256), (127, 127), (127 * 127)),
        # Even width and height with center outside image boundaries
        ((513, 513), (128, 128), ((128 / 2) - 1) * ((128 / 2) - 1)),  # Added center row/col outside of image
        # Uneven width and height with center outside image boundaries
        ((513, 513), (127, 127), ((127 // 2) - 1) * ((127 // 2) - 1)),  # Center row/col outside of image
        # Even width and height with center outside image boundaries
        ((-1, -1), (128, 128), ((128 / 2) * (128 / 2))),  # Added center row/col outside of image
        # Uneven width and height with center outside image boundaries
        ((-1, -1), (127, 127), (127 // 2) * (127 // 2)),  # Center row/col outside of image
    ])
    def test_draw_rectangle_around_center(self, center, size, expected_points):
        x, y = center
        w, h = size

        image = np.zeros((512, 512, 3), dtype=np.uint8)
        modified_image = draw_rectangle_around_center(image, x, y, w, h, value=(255, 0, 0))

        assert np.sum(modified_image != 0) == expected_points, f"Expected {expected_points} pixels to be set"
        assert image.shape == modified_image.shape, "Image shape changed"

    @pytest.mark.parametrize("points", [
        # Valid boundingRect
        np.array([(128, 128), (192, 192)]),
        # Invalid x
        np.array([(-4096, 128), (128, 128)]),
        # Invalid y
        np.array([(128, -4096), (128, 128)]),
        # Invalid w
        np.array([(0, 0), (4096, 128)]),
        # Invalid h
        np.array([(0, 0), (128, 4096)]),
        # All Invalid
        np.array([(-4096, -4096), (4096, 4096)])
    ])
    def test_clamp_bounding_rect(self, points):
        image_width = 512
        image_height = 512

        rect = boundingRect(points)

        x, y, w, h = clamp_bounding_rect(rect, image_width, image_height)

        assert 0 <= w <= image_width
        assert 0 <= h <= image_height

        assert 0 <= x < image_width
        assert 0 <= y < image_height

    @pytest.mark.parametrize(["points", "valid"], [
        # Valid boundingRect
        (np.array([(128, 128), (192, 192)]), True),
        # Invalid x
        (np.array([(-4096, 128), (128, 128)]), False),
        # Invalid y
        (np.array([(128, -4096), (128, 128)]), False),
        # Invalid w
        (np.array([(0, 0), (4096, 128)]), False),
        # Invalid h
        (np.array([(0, 0), (128, 4096)]), False),
        # All Invalid
        (np.array([(-4096, -4096), (4096, 4096)]), False)
    ])
    def test_sanity_checks_bounding_rects(self, points, valid):
        image_width = 512
        image_height = 512

        rect = boundingRect(points)

        assert sanity_checks_bounding_rects(rect, image_width, image_height) == valid

    @pytest.mark.parametrize(["image_dim", "roi", "offset"], [
        # Roi no change
        ((512, 512), (64, 64, 128, 128), 0),
        # Roi expanded within image boundaries
        ((512, 512), (64, 64, 128, 128), 10),
        # Roi shrunk within image boundaries
        ((512, 512), (64, 64, 128, 128), -10),
    ])
    def test_adjust_roi_within_boundaries(self, image_dim, roi, offset):
        w, h = image_dim
        image = np.zeros((h, w, 3), dtype=np.uint8)

        new_x, new_y, new_width, new_height = adjust_roi(image, roi, offset)

        assert new_x == roi[0] - offset
        assert new_y == roi[1] - offset
        assert new_width == roi[2] + 2 * offset
        assert new_height == roi[3] + 2 * offset

    @pytest.mark.parametrize(["image_dim", "roi", "offset"], [
        # Roi shrink to minimum
        ((512, 512), (40, 40, 20, 20), -10),
        # Roi shrink below minimum
        ((512, 512), (40, 40, 20, 20), -35),
        # Roi expanded beyond left
        ((512, 1024), (0, 64, 256, 128), 10),
        # Roi expanded beyond right
        ((512, 1024), (256, 64, 256, 128), 10),
        # Roi expanded beyond top
        ((1024, 512), (64, 0, 128, 256), 10),
        # Roi expanded beyond bottom
        ((1024, 512), (64, 256, 128, 256), 10),
        # Roi expanded beyond left and right
        ((512, 1024), (0, 64, 512, 128), 10),
        # Roi expanded beyond top and bottom
        ((1024, 512), (64, 0, 128, 512), 10),
        # Roi expanded beyond top, left, bottom and right
        ((512, 512), (0, 0, 512, 512), 10),
    ])
    def test_adjust_roi_boundary_conditions(self, image_dim, roi, offset):
        w, h = image_dim
        image = np.zeros((h, w, 3), dtype=np.uint8)

        new_x, new_y, new_width, new_height = adjust_roi(image, roi, offset)

        assert 0 <= new_x < w, f"{roi} x should be expanded by {offset} within image width"
        assert 0 <= new_y < h, f"{roi} y should be expanded by {offset} within image width"
        assert 1 <= new_width <= w, f"{roi} width should be at least 1 and within image width"
        assert 1 <= new_height <= h, f"{roi} width should be at least 1 and within image width"
        assert 1 <= new_x + new_width <= w, f"{roi} width should be expanded by {offset} within image width"
        assert 1 <= new_y + new_height <= h, f"{roi} height should be expanded by {offset} within image width"

    @pytest.mark.parametrize(["image_dim", "roi", "offset"], [
        # Roi no change
        ((512, 512), (64, 64, 128, 128), 0),
        # Roi expanded within image boundaries
        ((512, 512), (64, 64, 128, 128), 10),
        # Roi shrunk within image boundaries
        ((512, 512), (64, 64, 128, 128), -10),
    ])
    def test_adjust_image_roi_within_boundaries(self, image_dim, roi, offset):
        w, h = image_dim

        image_roi = ImageROI()
        image_roi.roi.pos.x, image_roi.roi.pos.y = roi[0], roi[1]
        image_roi.roi.width, image_roi.roi.height = roi[2], roi[3]

        image = np.zeros((h, w, 3), dtype=np.uint8)

        adjust_image_roi(image, image_roi, offset)

        assert image_roi.roi.pos.x == roi[0] - offset
        assert image_roi.roi.pos.y == roi[1] - offset
        assert image_roi.roi.width == roi[2] + 2 * offset
        assert image_roi.roi.height == roi[3] + 2 * offset

    @pytest.mark.parametrize(["image_dim", "roi", "offset"], [
        # Roi shrink to minimum
        ((512, 512), (40, 40, 20, 20), -10),
        # Roi shrink below minimum
        ((512, 512), (40, 40, 20, 20), -35),
        # Roi expanded beyond left
        ((512, 1024), (0, 64, 256, 128), 10),
        # Roi expanded beyond right
        ((512, 1024), (256, 64, 256, 128), 10),
        # Roi expanded beyond top
        ((1024, 512), (64, 0, 128, 256), 10),
        # Roi expanded beyond bottom
        ((1024, 512), (64, 256, 128, 256), 10),
        # Roi expanded beyond left and right
        ((512, 1024), (0, 64, 512, 128), 10),
        # Roi expanded beyond top and bottom
        ((1024, 512), (64, 0, 128, 512), 10),
        # Roi expanded beyond top, left, bottom and right
        ((512, 512), (0, 0, 512, 512), 10),
    ])
    def test_adjust_image_roi_boundary_conditions(self, image_dim, roi, offset):
        w, h = image_dim
        offset = offset

        image_roi = ImageROI()
        image_roi.roi.pos.x, image_roi.roi.pos.y = roi[0], roi[1]
        image_roi.roi.width, image_roi.roi.height = roi[2], roi[3]

        image = np.zeros((h, w, 3), dtype=np.uint8)

        adjust_image_roi(image, image_roi, offset)

        assert 0 <= image_roi.roi.pos.x <= w, f"{roi} x should be expanded by {offset} within image width"
        assert 0 <= image_roi.roi.pos.y <= h, f"{roi} y should be expanded by {offset} within image width"
        assert 1 <= image_roi.roi.width <= w, f"{roi} width should be at least 1 and within image width"
        assert 1 <= image_roi.roi.height <= h, f"{roi} width should be at least 1 and within image width"
        assert 1 <= image_roi.roi.pos.x + image_roi.roi.width <= w, f"{roi} width should be expanded by {offset} within image width"
        assert 1 <= image_roi.roi.pos.y + image_roi.roi.height <= h, f"{roi} height should be expanded by {offset} within image width"

    @pytest.mark.parametrize(["mask", "offset", "fill_value"], [
        # Unchanged empty mask
        (np.empty((0, 0), dtype=np.uint8), 0, 0),
        # Expand empty mask without fill
        (np.empty((0, 0), dtype=np.uint8), 1, 0),
        # Expand empty mask with fill
        (np.empty((0, 0), dtype=np.uint8), 1, 1),
        # Unchanged zero mask
        (np.zeros((512, 512), dtype=np.uint8), 0, 0),
        # Expand zero mask without
        (np.zeros((512, 512), dtype=np.uint8), 10, 0),
        # Shrink zero mask without
        (np.zeros((512, 512), dtype=np.uint8), -10, 0),
    ])
    def test_adjust_mask(self, mask, offset, fill_value):
        new_mask = adjust_mask(mask, offset, fill_value=fill_value)
        assert np.all(new_mask == fill_value)
        assert np.all(new_mask.shape[:2] == np.array(mask.shape[:2]) + (offset * 2))

    def test_adjust_mask_shrink_empty_mask(self):
        mask = np.empty((0, 0), dtype=np.uint8)
        new_mask = adjust_mask(mask, -1, fill_value=0)
        assert np.all(new_mask == 0)
        assert np.all(new_mask.shape[:2] == np.array(mask.shape[:2]))

    def test_adjust_mask_unchanged_random_mask(self):
        mask = np.random.randint(0, 2, size=(512, 512), dtype=np.uint8)
        new_mask = adjust_mask(mask, 0, fill_value=0)
        assert np.array_equal(mask, new_mask)
        assert np.all(new_mask.shape[:2] == mask.shape[:2])

    def test_adjust_mask_expand_random_mask(self):
        offset = 10
        fill = 0
        mask = np.random.randint(0, 2, size=(512, 512), dtype=np.uint8)
        new_mask = adjust_mask(mask, 10, fill_value=fill)
        assert np.array_equal(
            new_mask[offset:offset + mask.shape[0], offset:offset + mask.shape[1]],
            mask
        )
        assert np.all(new_mask.shape[:2] == np.array(mask.shape[:2]) + 20)
        # Newly added areas should be filled with fill
        assert np.all(new_mask[0:offset, :] == fill)  # Top
        assert np.all(new_mask[:, 0:offset] == fill)  # Left
        assert np.all(new_mask[-offset:, :] == fill)  # Bottom
        assert np.all(new_mask[:, -offset:] == fill)  # Right

    def test_adjust_mask_shrink_random_mask(self):
        offset = -10
        mask = np.random.randint(0, 2, size=(512, 512), dtype=np.uint8)
        new_mask = adjust_mask(mask, offset, fill_value=0)

        abs_offset = abs(offset)
        expected_slice = (
            slice(abs_offset, mask.shape[0] - abs_offset),
            slice(abs_offset, mask.shape[1] - abs_offset)
        )
        assert np.array_equal(new_mask, mask[expected_slice])
        assert np.all(new_mask.shape[:2] == np.array(mask.shape[:2]) - 20)

    @pytest.mark.parametrize(["point1", "point2", "t", "expected_result"], [
        # Validate interpolation
        ((1.0, 1.0, 1.0), (2.0, 2.0, 2.0), 0.25, (1.25, 1.25, 1.25)),
        ((1.0, 1.0, 1.0), (2.0, 2.0, 2.0), 0.5, (1.5, 1.5, 1.5)),
        ((1.0, 1.0, 1.0), (2.0, 2.0, 2.0), 0.75, (1.75, 1.75, 1.75)),
        # point1 == point2
        ((1.0, 1.0, 1.0), (1.0, 1.0, 1.0), 0.5, (1.0, 1.0, 1.0)),
        # t==0 => return point1
        ((1.0, 1.0, 1.0), (2.0, 2.0, 2.0), 0.0, (1.0, 1.0, 1.0)),
        # t==1 => return point2
        ((1.0, 1.0, 1.0), (2.0, 2.0, 2.0), 1.0, (2.0, 2.0, 2.0)),
    ])
    def test_intersection_point_valid_input(self, point1, point2, t, expected_result):
        assert intersection_point(point1, point2, t) == expected_result

    @pytest.mark.parametrize(["point1", "point2", "t", "expected_result"], [
        # t < 0
        ((1.0, 1.0, 1.0), (1.0, 1.0, 1.0), -1.0, (1.0, 1.0, 1.0)),
        # t > 1
        ((1.0, 1.0, 1.0), (2.0, 2.0, 2.0), 2.0, (1.0, 1.0, 1.0)),
    ])
    def test_intersection_point_invalid_t(self, point1, point2, t, expected_result):
        assert pytest.raises(ValueError, intersection_point, point1, point2, t)

    @pytest.mark.parametrize(["point1", "point2", "expected_distance"], [
        # point1 == point2
        ((1.0, 1.0, 1.0), (1.0, 1.0, 1.0), 0.0),
        # point1 < point2
        ((0.0, 0.0, 0.0), (1.0, 1.0, 1.0), math.sqrt(3)),
        # point1 > point2
        ((1.0, 1.0, 1.0), (0.0, 0.0, 0.0), math.sqrt(3)),
        # point1 == point2 == (0.0, 0.0, 0.0)
        ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    ])
    def test_distance(self, point1, point2, expected_distance):
        assert distance(point1, point2) == expected_distance

    def test_intersecting_spheres_empty_list(self):
        # Empty spheres list
        point1, point2 = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        intersections = intersecting_spheres(point1, point2, [])
        assert len(intersections) == 0

    def test_intersecting_spheres_input_order_kept(self):
        # Line intersects both spheres, sphere2 closer than sphere 1
        point1, point2 = (0.0, 1.0, 1.0), (1.5, 1.0, 1.0)
        spheres = [
            ("sphere1", (1.0, 1.0, 1.0), 1.0),
            ("sphere2", (1.5, 1.0, 1.0), 1.0)
        ]
        intersections = intersecting_spheres(point1, point2, spheres)

        # Order should be kept
        assert intersections[0][1] == spheres[0][0]
        assert intersections[1][1] == spheres[1][0]

        assert intersections[0][0] == 0.0
        assert intersections[1][0] == 0.5

    def test_intersecting_spheres_input_order_reversed(self):
        # Line intersects both spheres, sphere2 closer than sphere 1
        point1, point2 = (0.0, 1.0, 1.0), (1.5, 1.0, 1.0)
        spheres = [
            ("sphere1", (1.5, 1.0, 1.0), 1.0),
            ("sphere2", (1.0, 1.0, 1.0), 1.0)
        ]
        intersections = intersecting_spheres(point1, point2, spheres)

        # Order should be reversed
        assert intersections[0][1] == spheres[1][0]
        assert intersections[1][1] == spheres[0][0]

        assert intersections[0][0] == 0.0
        assert intersections[1][0] == 0.5

    def test_intersecting_spheres_one_intersection(self):
        # Line one sphere only
        point1, point2 = (0.0, 1.0, 1.0), (1.5, 1.0, 1.0)
        spheres = [
            ("sphere1", (1.5, 1.0, 1.0), 1.0),
            ("sphere2", (5.0, 5.0, 5.0), 1.0)
        ]
        intersections = intersecting_spheres(point1, point2, spheres)

        # Only sphere one remains
        assert intersections[0][1] == spheres[0][0]
        assert intersections[0][0] == 0.5

    def test_intersecting_spheres_invalid_sphere_radius(self):
        point1, point2 = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        spheres = [
            ("sphere1", (1.0, 1.0, 1.0), -1.0),
        ]
        assert pytest.raises(ValueError, intersecting_spheres, point1, point2, spheres)

    @pytest.mark.parametrize(
        ["point1", "point2", "sphere_center", "sphere_radius", "intersects"],
        [
            # point1 == point2 == sphere_center, no radius
            ((1, 1, 1), (1, 1, 1), (1, 1, 1), 0.0, True),
            # point1 == point2 != sphere_center
            ((1, 1, 1), (1, 1, 1), (0.95, 0.95, 0.95), 0.1, True),
            # point1 != point2 == sphere_center, no radius
            ((0.0, 0.0, 0.0), (1.0, 1.0, 1.0), (1.0, 1.0, 1.0), 0.0, True),
            # Line intersects sphere exactly at the center
            ((0, 0, 0), (2, 2, 2), (1, 1, 1), 0.0, True),
            # Line ends exactly at sphere surface
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0), 1.0, True),
            # Line tangent to sphere
            ((1.0, 2.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0, True),
            # Line entirely inside sphere
            ((0.5, 0.5, 0.5), (1.5, 1.5, 1.5), (1.0, 1.0, 1.0), 1.0, True),
            # Line segment outside sphere
            ((3.0, 3.0, 3.0), (4.0, 4.0, 4.0), (1.0, 1.0, 1.0), 1.0, False),
            # Line segment parallel to sphere surface
            ((0.0, 2.0, 0.0), (0.0, 3.0, 0.0), (0.0, 0.0, 0.0), 1.0, False)
        ]
    )
    def test_does_line_intersect_sphere(self, point1, point2, sphere_center, sphere_radius, intersects):
        assert does_line_intersect_sphere(point1, point2, sphere_center, sphere_radius) == intersects

    def test_does_line_intersect_sphere_invalid_radius(self):
        assert pytest.raises(ValueError, does_line_intersect_sphere, (1, 1, 1), (1, 1, 1), (1.0, 1.0, 1.0), -1.0)

    @pytest.mark.parametrize(
        ["point1", "point2", "sphere_center", "sphere_radius", "intersects_at"],
        [
            # point1 == point2 == sphere_center, no radius
            ((1, 1, 1), (1, 1, 1), (1, 1, 1), 0.0, [0.0]),
            # point1 == point2 != sphere_center
            ((1, 1, 1), (1, 1, 1), (0.95, 0.95, 0.95), 0.1, [0.0]),
            # point1 == point2, outside sphere
            ((2.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0, None),
            # point1 != point2 == sphere_center, no radius
            ((0.0, 0.0, 0.0), (1.0, 1.0, 1.0), (1.0, 1.0, 1.0), 0.0, [1.0, 1.0]),
            # Line intersects sphere exactly at the center
            ((0, 0, 0), (2, 2, 2), (1, 1, 1), 0.0, [0.5, 0.5]),
            # Line ends exactly at sphere surface
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0), 1.0, [1.0]),
            # Line starts inside sphere and exits once
            ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0, [0.5]),
            # Line tangent to sphere
            ((1.0, 2.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0, [1.0, 1.0]),
            # Line entirely inside sphere
            ((0.5, 0.5, 0.5), (1.5, 1.5, 1.5), (1.0, 1.0, 1.0), 1.0, [0.0, 1.0]),
            # Line segment outside sphere
            ((3.0, 3.0, 3.0), (4.0, 4.0, 4.0), (1.0, 1.0, 1.0), 1.0, None),
            # Line segment parallel to sphere surface
            ((0.0, 2.0, 0.0), (0.0, 3.0, 0.0), (0.0, 0.0, 0.0), 1.0, None),
        ]
    )
    def test_compute_line_intersection_point(self, point1, point2, sphere_center, sphere_radius, intersects_at):
        assert (compute_line_intersection_point(point1, point2, sphere_center, sphere_radius) == intersects_at)

    @pytest.mark.parametrize("direction_vector", [
        np.array([0, 0, 0]),
        np.array([1e-10, 0, 0])
    ])
    def test_compute_direction_vector_angle_small_vector(self, direction_vector):
        assert pytest.raises(ValueError, compute_direction_vector_angle, direction_vector)

    def test_zero_floor_vector(self):
        angle = compute_direction_vector_angle(np.array([1, 0, 0]), np.array([0, 0, 0]))
        assert np.isnan(angle)

    def test_vertical_direction_vector(self):
        angle = compute_direction_vector_angle(np.array([0, 1, 0]))
        assert angle == 90.0

    def test_negative_vertical_direction_vector(self):
        angle = compute_direction_vector_angle(np.array([0, -1, 0]))
        assert angle == -90.0

    def test_horizontal_direction_vector_x(self):
        angle = compute_direction_vector_angle(np.array([1, 0, 0]))
        assert angle == 0.0

    def test_horizontal_direction_vector_z(self):
        angle = compute_direction_vector_angle(np.array([0, 0, 1]))
        assert angle == 0.0

    def test_angle_45_degrees(self):
        angle = compute_direction_vector_angle(np.array([1, 1, 0]))
        assert angle == 45.0

    def test_non_unity_floor_vector(self):
        angle = compute_direction_vector_angle(np.array([1, 1, 0]), np.array([0, 2, 0]))
        assert angle == 45.0

    def test_non_standard_floor_vector(self):
        angle = compute_direction_vector_angle(np.array([1, 0, 0]), np.array([1, 0, 0]))
        assert angle == 90.0

    def test_direction_perpendicular_to_floor(self):
        angle = compute_direction_vector_angle(np.array([0, 1, 0]), np.array([1, 0, 0]))
        assert angle == 0.0

    def test_negative_components(self):
        angle = compute_direction_vector_angle(np.array([-1, 0, 0]))
        assert angle == 0.0

    def test_3d_direction_vector(self):
        angle = compute_direction_vector_angle(np.array([1, 1, 1]))
        expected_angle = np.degrees(np.arctan2(1, np.sqrt(2)))
        assert angle == expected_angle

    @pytest.mark.parametrize("dimensions", [
        (-1.0, 1.0, 1.0),  # Invalid width
        (1.0, -1.0, 1.0),  # Invalid height
        (1.0, 1.0, -1.0),  # Invalid depth
        (-1.0, -1.0, -1.0),  # Invalid everything
    ])
    def test_intersecting_cuboids_invalid_cuboid_dimensions(self, dimensions):
        assert pytest.raises(ValueError, intersecting_cuboids, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), [
            ("cuboid1", (1.0, 1.0, 1.0), (0.0, 0.0, 0.0, 1.0), dimensions),
        ])

    def test_intersecting_cuboids_invalid_rotation(self):
        point1, point2 = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)
        cuboids = [("cuboid1", (1.0, 1.0, 1.0), (0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 1.0))]
        assert pytest.raises(ValueError, intersecting_cuboids, point1, point2, cuboids)

    def test_intersecting_cuboids_all_zero(self):
        point1, point2 = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        cuboids = [("cuboid1", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 1
        assert intersections[0][1] == cuboids[0][0]

    def test_intersecting_cuboids_zero_length_line_segment_contained_inside_cuboid(self):
        point1, point2 = (0.5, 0.5, 0.5), (0.5, 0.5, 0.5)
        cuboids = [("cuboid1", (1.0, 1.0, 1.0), (0.0, 0.0, 0.0, 1.0), (1.0, 1.0, 1.0))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 1
        assert intersections[0][0] == 0.0

    def test_intersecting_cuboids_line_segment_contained_inside_cuboid(self):
        point1, point2 = (-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)
        cuboids = [("cuboid1", (0, 0, 0), (0.0, 0.0, 0.0, 1.0), (2, 2, 2))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 1
        assert intersections[0][0] == 0.0

    def test_intersecting_cuboids_line_outside_cuboids(self):
        point1, point2 = (2.0, 2.0, 2.0), (-2.0, -2.0, 2.0)
        cuboids = [
            ("cuboid1", (0, 0, 0), (0.0, 0.0, 0.0, 1.0), (2, 2, 2)),
            ("cuboid2", (2.0, 0, 0), (0.0, 0.0, 0.0, 1.0), (2, 2, 2))
        ]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 0

    def test_intersecting_cuboids_line_intersects_with_end_inside_cuboid(self):
        point1, point2 = (2.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        cuboids = [("cuboid1", (0, 0, 0), (0.0, 0.0, 0.0, 1.0), (1, 1, 1))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 1
        assert intersections[0][0] == 1.5

    def test_intersecting_cuboids_line_intersects_with_start_inside_cuboid(self):
        point1, point2 = (0.0, 0.0, 0.0), (2.0, 0.0, 0.0)
        cuboids = [("cuboid1", (0, 0, 0), (0.0, 0.0, 0.0, 1.0), (1, 1, 1))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 1
        assert intersections[0][0] == 0.5

    def test_intersecting_cuboids_no_intersection_beyond_point2(self):
        point1, point2 = (0.0, 0.0, 0.0), (2.0, 0.0, 0.0)
        cuboids = [("cuboid1", (3.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (1.0, 1.0, 1.0))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 0

    def test_intersecting_cuboids_line_intersects_multiple_cuboids_incorrect_input_order(self):
        point1, point2 = (2.0, 0.0, 0.0), (-2.0, 0.0, 0.0)
        cuboids = [
            ("cuboid1", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (1, 1, 1)),
            ("cuboid2", (1.0, 0, 0), (0.0, 0.0, 0.0, 1.0), (1, 1, 1))
        ]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 2

        # Order must be reversed
        assert intersections[0][1] == cuboids[1][0]
        assert intersections[1][1] == cuboids[0][0]

        assert intersections[0][0] == 0.5
        assert intersections[1][0] == 1.5

    def test_intersecting_cuboids_line_intersects_multiple_cuboids_correct_input_order(self):
        point1, point2 = (2.0, 0.0, 0.0), (-2.0, 0.0, 0.0)
        cuboids = [
            ("cuboid1", (1.0, 0, 0), (0.0, 0.0, 0.0, 1.0), (1, 1, 1)),
            ("cuboid2", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (1, 1, 1))
        ]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 2

        # Order must be kept
        assert intersections[0][1] == cuboids[0][0]
        assert intersections[1][1] == cuboids[1][0]

        assert intersections[0][0] == 0.5
        assert intersections[1][0] == 1.5

    @pytest.mark.parametrize(["point1", "point2"], [
        # Top edges
        ((1.0, 1.0, 1.0), (-1.0, 1.0, 1.0)),
        ((1.0, 1.0, 1.0), (1.0, -1.0, 1.0)),
        ((-1.0, -1.0, 1.0), (1.0, -1.0, 1.0)),
        ((-1.0, -1.0, 1.0), (-1.0, 1.0, 1.0)),
        # Vertical edges
        ((1.0, 1.0, 1.0), (1.0, 1.0, -1.0)),
        ((-1.0, 1.0, 1.0), (-1.0, 1.0, -1.0)),
        ((-1.0, -1.0, 1.0), (-1.0, -1.0, -1.0)),
        ((1.0, -1.0, 1.0), (1.0, -1.0, -1.0)),
        # Bottom edges
        ((1.0, 1.0, -1.0), (-1.0, 1.0, -1.0)),
        ((1.0, 1.0, -1.0), (1.0, -1.0, -1.0)),
        ((-1.0, 1.0, -1.0), (-1.0, -1.0, -1.0)),
        ((-1.0, -1.0, -1.0), (1.0, -1.0, -1.0)),
        # Top face
        ((1.0, 1.0, 1.0), (-1.0, -1.0, 1.0)),
        # Bottom face
        ((1.0, 1.0, -1.0), (-1.0, -1.0, -1.0)),
        # Vertical faces
        ((1.0, 1.0, 1.0), (-1.0, 1.0, -1.0)),
        ((1.0, 1.0, 1.0), (1.0, -1.0, -1.0)),
        ((-1.0, -1.0, 1.0), (-1.0, 1.0, -1.0)),
        ((-1.0, -1.0, 1.0), (1.0, -1.0, -1.0)),
    ])
    def test_intersecting_cuboids_segment_on_edge(self, point1, point2):
        cuboids = [("cuboid1", (0, 0, 0), (0.0, 0.0, 0.0, 1.0), (2, 2, 2))]
        intersections = intersecting_cuboids(point1, point2, cuboids)
        assert len(intersections) == 1
        assert intersections[0][0] == 0.0

    @pytest.fixture(scope="function")
    def transform_matrix(self, request):
        seq, angles = request.param
        transform_matrix = np.eye(4)
        transform_matrix[:3, :3] = Rotation.from_euler(seq, angles, degrees=True).as_matrix()
        return transform_matrix

    ROTATION_CASES = [
        (('xyz', [0, 0, 0]), [0, 0, 0, 1]),
        (('x', 90), [0.70710678, 0.0, 0.0, 0.70710678]),
        (('x', 180), [1.0, 0.0, 0.0, 0.0]),
        (('x', 270), [-0.70710678, 0.0, 0.0, 0.70710678]),
        (('y', 90), [0.0, 0.70710678, 0.0, 0.70710678]),
        (('y', 180), [0.0, 1.0, 0.0, 0.0]),
        (('y', 270), [0.0, -0.70710678, 0.0, 0.70710678]),
        (('z', 90), [0.0, 0.0, 0.70710678, 0.70710678]),
        (('z', 180), [0.0, 0.0, 1.0, 0.0]),
        (('z', 270), [0.0, 0.0, -0.70710678, 0.70710678]),
    ]

    TRANSLATION_CASES = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [-1.0, -1.0, -1.0],
    ]

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_pose_from_transform_matrix_valid_rotations(self, transform_matrix, quaternion):
        pose = get_pose_from_transform_matrix(transform_matrix)

        pose_quat = np.array([
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        ])

        assert np.allclose(pose_quat, quaternion)
        assert np.isclose(np.linalg.norm(pose_quat), 1.0, atol=1e-6)
        assert [pose.position.x, pose.position.y, pose.position.z] == [0.0, 0.0, 0.0]

    @pytest.mark.parametrize("translation", TRANSLATION_CASES)
    def test_get_pose_from_transform_matrix_valid_translations(self, translation):
        matrix = np.eye(4)
        matrix[:3, 3] = translation
        pose = get_pose_from_transform_matrix(matrix)

        pose_quat = [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        ]
        assert pose_quat == [0.0, 0.0, 0.0, 1.0]
        assert [pose.position.x, pose.position.y, pose.position.z] == translation

    def test_get_pose_from_transform_matrix_invalid_matrix(self):
        matrix = np.zeros((4, 4))
        assert pytest.raises(ValueError, get_pose_from_transform_matrix, matrix)

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_transform_matrix_from_pose_valid_rotations(self, transform_matrix, quaternion):
        pose = geometry_msgs.msg.Pose()
        pose.orientation.x = quaternion[0]
        pose.orientation.y = quaternion[1]
        pose.orientation.z = quaternion[2]
        pose.orientation.w = quaternion[3]

        matrix = get_transform_matrix_from_pose(pose)

        assert np.allclose(matrix, transform_matrix)
        assert np.all(matrix[:3, 3] == [0.0, 0.0, 0.0])

    @pytest.mark.parametrize("translation", TRANSLATION_CASES)
    def test_get_transform_matrix_from_pose_valid_translations(self, translation):
        pose = geometry_msgs.msg.Pose()
        pose.position.x = translation[0]
        pose.position.y = translation[1]
        pose.position.z = translation[2]

        matrix = get_transform_matrix_from_pose(pose)

        assert np.all(matrix[:3, 3] == translation), "translation should not change during conversion"
        assert np.all(matrix[:3, :3] == np.eye(3)), "rotation should not change from default during conversion with translation only"

    def test_get_transform_matrix_from_pose_invalid_rotations(self):
        pose = geometry_msgs.msg.Pose()
        pose.orientation.x = 0
        pose.orientation.y = 0
        pose.orientation.z = 0
        pose.orientation.w = 0

        assert pytest.raises(ValueError, get_transform_matrix_from_pose, pose)

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_transform_matrix_valid_rotations(self, transform_matrix, quaternion):
        matrix = get_transform_matrix(transform_matrix[:3, :3], transform_matrix[:3, 3])
        assert np.all(matrix == transform_matrix)

    @pytest.mark.parametrize("translation", TRANSLATION_CASES)
    def test_get_transform_matrix_valid_translations(self, translation):
        transform_matrix = np.eye(4)
        transform_matrix[:3, 3] = translation
        matrix = get_transform_matrix(transform_matrix[:3, :3], transform_matrix[:3, 3])
        assert np.all(matrix == transform_matrix)

    @pytest.mark.parametrize("translation", TRANSLATION_CASES)
    def test_get_transform_matrix_from_translation(self, translation):
        matrix = get_transform_matrix_from_translation(translation)
        assert np.all(matrix[:3, 3] == translation), "translation should not change during conversion"

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_transform_matrix_from_q_valid_rotations(self, transform_matrix, quaternion):
        matrix = get_transform_matrix_from_q(np.array(quaternion), np.array([0.0, 0.0, 0.0]))
        assert np.allclose(matrix, transform_matrix), "matrix should not change during conversion"

    @pytest.mark.parametrize("translation", TRANSLATION_CASES)
    def test_get_transform_matrix_from_q_valid_translations(self, translation):
        matrix = get_transform_matrix_from_q(np.array([0.0, 0.0, 0.0, 1.0]), translation)
        assert np.all(matrix[:3, :3] == np.eye(3)), "rotation should not change during conversion with translation only"
        assert np.all(matrix[:3, 3] == translation), "translation should not change during conversion"

    def test_get_transform_matrix_from_q_invalid_quaternion(self):
        assert pytest.raises(ValueError, get_transform_matrix_from_q, np.array([0.0, 0.0, 0.0, 0.0]), np.array([0.0, 0.0, 0.0]))

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_quaternion_from_rotation_matrix(self, transform_matrix, quaternion):
        q = get_quaternion_from_rotation_matrix(transform_matrix[:3, :3])
        assert np.allclose(q, quaternion), "rotation should not change during conversion"

    def test_get_quaternion_from_rotation_matrix_invalid_rotation_matrix(self):
        assert pytest.raises(ValueError, get_quaternion_from_rotation_matrix, np.zeros((3, 3)))

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_quaternion_from_transform_matrix(self, transform_matrix, quaternion):
        q = get_quaternion_from_transform_matrix(transform_matrix)
        assert np.allclose(q, quaternion), "rotation should not change during conversion"

    def test_get_quaternion_from_transform_matrix_invalid_rotation_matrix(self):
        assert pytest.raises(ValueError, get_quaternion_from_rotation_matrix, np.zeros((4, 4)))

    @pytest.mark.parametrize("translation", TRANSLATION_CASES)
    def test_get_translation_from_transform_matrix(self, translation):
        transform_matrix = np.eye(4)
        transform_matrix[:3, 3] = translation
        tran = get_translation_from_transform_matrix(transform_matrix)
        assert np.all(tran == translation)

    @pytest.mark.parametrize(["transform_matrix", "quaternion"], ROTATION_CASES, indirect=["transform_matrix"])
    def test_get_rotation_from_transform_matrix(self, transform_matrix, quaternion):
        rot = get_rotation_from_transform_matrix(transform_matrix)
        assert np.all(rot == transform_matrix[:3, :3])
        assert np.allclose(Rotation.from_matrix(rot).as_quat(True), quaternion)