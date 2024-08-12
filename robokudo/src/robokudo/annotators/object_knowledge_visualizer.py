import copy
from typing import Dict, List

import cv2
import py_trees
import numpy
import numpy.typing as npt
import open3d as o3d

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
from robokudo.cas import CASViews
import robokudo.types.tf
from robokudo.descriptors.object_knowledge.object_knowledge_iai_kitchen import ObjectKnowledge
from robokudo.utils.module_loader import ModuleLoader
from robokudo.utils.o3d_helper import get_mask_from_pointcloud
import robokudo.utils.transform


def get_transform_matrix_from_object_knowledge(ok: ObjectKnowledge):
    return robokudo.utils.transform.get_transform_matrix_from_q(
        quaternion=[ok.orientation_x, ok.orientation_y, ok.orientation_z, ok.orientation_w],
        translation=[ok.position_x, ok.position_y, ok.position_z]
    )


def get_bb_size_from_object_knowledge(ok: ObjectKnowledge):
    return numpy.array([ok.x_size, ok.y_size, ok.z_size])


def get_obb_from_size_and_transform(bb_size: npt.NDArray, transform: npt.NDArray) -> o3d.geometry.OrientedBoundingBox:
    """

    :param bb_size: Numpy array with 3 elements for BoundingBox size in X,Y,Z
    :param transform: 4x4 numpy array
    :return: o3d.geometry.OrientedBoundingBox
    """
    return o3d.geometry.OrientedBoundingBox(
        center=robokudo.utils.transform.get_translation_from_transform_matrix(transform),
        R=robokudo.utils.transform.get_rotation_from_transform_matrix(transform),
        extent=bb_size)


def get_obb_for_object_and_transform(object_knowledge: ObjectKnowledge, transform: npt.NDArray) \
        -> o3d.geometry.OrientedBoundingBox:
    """
    Get an OBB only for THIS object and not any descendants.

    :param object_knowledge:
    :param transform: Transformation matrix describing the position of the object.
                      This is usually used for objects that have been perceived and do not have fixed
                      Position/Orientation information.
    :return: A OrientedBoundingbox
    """
    mug_bb_size = numpy.array([
        object_knowledge.x_size,
        object_knowledge.y_size,
        object_knowledge.z_size
    ])
    return get_obb_from_size_and_transform(mug_bb_size, transform)


def get_obb_for_child_object_and_transform(object_knowledge: ObjectKnowledge, parent_transform: npt.NDArray) \
        -> o3d.geometry.OrientedBoundingBox:
    object_transform = get_transform_matrix_from_object_knowledge(object_knowledge)
    object_transform = parent_transform @ object_transform
    object_bb_size = get_bb_size_from_object_knowledge(object_knowledge)
    object_bb = get_obb_from_size_and_transform(object_bb_size, object_transform)
    object_bb.color = [1.0, 0, 0]

    return object_bb


def get_obbs_for_object_and_childs(object_knowledge: ObjectKnowledge, transform: npt.NDArray) \
        -> Dict[str, o3d.geometry.OrientedBoundingBox]:
    obbs = {
        object_knowledge.name: get_obb_for_object_and_transform(object_knowledge, transform)
    }

    for component in object_knowledge.components:
        obbs[component.name] = get_obb_for_child_object_and_transform(component, transform)

    for feature in object_knowledge.features:
        obbs[feature.name] = get_obb_for_child_object_and_transform(feature, transform)

    return obbs


class ObjectKnowledgeVisualizer(robokudo.annotators.core.BaseAnnotator):
    """
    This annotator shows the reference frame of an object and its components/features.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.object_knowledge_base_ros_package = "robokudo"
                self.object_knowledge_base_name = "object_knowledge_iai_kitchen"

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="ObjectKnowledgeVisualizer", descriptor=Descriptor()):
        super().__init__(name, descriptor)
        self.object_kb = None
        self.load_object_knowledge_base()

    def load_object_knowledge_base(self) -> None:
        module_loader = ModuleLoader()
        self.object_kb = module_loader.load_object_knowledge_base(
            self.descriptor.parameters.object_knowledge_base_ros_package,
            self.descriptor.parameters.object_knowledge_base_name)

    def get_2d_corner_points_from_3d_bb(self, object_bb):
        # Create the 2D Boundingbox/ROI based on the OBB
        pc_cam_intrinsics = self.get_cas().get(robokudo.cas.CASViews.PC_CAM_INTRINSIC)
        assert (isinstance(pc_cam_intrinsics, o3d.camera.PinholeCameraIntrinsic))
        k = pc_cam_intrinsics.intrinsic_matrix
        corner_points = numpy.asarray(object_bb.get_box_points())
        uvd = corner_points @ k.T
        corner_points_in_2d_x = (uvd[:, 0] / uvd[:, 2]).astype(int)
        corner_points_in_2d_y = (uvd[:, 1] / uvd[:, 2]).astype(int)
        # We have to respect the ratio of the depth and rgb image to properly project back.
        # Invert from RGB-> Depth to Depth->RGB
        color2depth_ratio = self.get_cas().get(robokudo.cas.CASViews.COLOR2DEPTH_RATIO)
        depth2color_ratio = (1 / color2depth_ratio[0], 1 / color2depth_ratio[1])
        x_scaled = (corner_points_in_2d_x * depth2color_ratio[0]).astype(int)
        y_scaled = (corner_points_in_2d_y * depth2color_ratio[1]).astype(int)
        corner_points_in_2d_xy = numpy.stack((x_scaled, y_scaled), axis=1)

        # 0: x, 1: y, 2: w, 3: h
        return cv2.boundingRect(corner_points_in_2d_xy)

    def update(self):
        self.load_object_knowledge_base()
        cloud = self.get_cas().get(CASViews.CLOUD)
        object_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        t = robokudo.utils.transform.get_transform_matrix(
            robokudo.utils.transform.get_rotation_matrix_from_q(
                [0.5745206288180745, 0.666488383502241, -0.3599883019817597, 0.31004468090154913]),
            numpy.array([0.2020410562464292, -0.10916767217331147, 1.095503650235392])
        )
        object_frame.transform(t)

        # Visualization has two steps:
        # 1) Visualize the object with the estimated pose
        # 2) Visualize components and features
        obbs = get_obbs_for_object_and_childs(self.object_kb.entries["Mug"], t)
        obbs_list = []

        for o_key, o_value in obbs.items():
            self.get_2d_corner_points_from_3d_bb(o_value)
            obbs_list.append(o_value)

        visualized_geometries = [cloud, object_frame]
        visualized_geometries.extend(obbs_list)

        # geometries = [
        #     {"name": "World frame", "geometry": object_frame},
        #     {"name": "Cloud", "geometry": cloud},
        #     {"name": "mugbb", "geometry": mug_bb},
        #     {"name": "mugopeningbb", "geometry": mug_opening_bb},
        #     {"name": "mugbottombb", "geometry": mug_bottom_bb},
        # ]
        self.get_annotator_output_struct().set_geometries(visualized_geometries)

        return py_trees.Status.SUCCESS
