import copy
from typing import Dict

import cv2
import numpy
import numpy as np
import numpy.typing as npt
import open3d as o3d
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
import robokudo.types.cv
import robokudo.types.tf
import robokudo.utils.annotator_helper
import robokudo.utils.transform
import robokudo.utils.type_conversion
from robokudo.cas import CASViews
from robokudo.descriptors.object_knowledge.object_knowledge_iai_kitchen import ObjectKnowledge
from robokudo.object_knowledge_base import BaseObjectKnowledgeBase
from robokudo.types.scene import ParthoodComponentHypothesis, ParthoodHypothesis, ParthoodFeatureHypothesis
from robokudo.utils.module_loader import ModuleLoader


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


def draw_wireframe_of_obb_into_image(cas: robokudo.cas.CAS, image: npt.NDArray,
                                     obb: o3d.geometry.OrientedBoundingBox) -> None:
    projected_corners = get_2d_corner_points_from_3d_bb(cas, obb)
    edges = [
        (0, 1), (1, 7), (7, 2), (2, 0),  # Bottom face edges
        (3, 6), (6, 4), (4, 5), (5, 3),  # Top face edges
        (0, 3), (1, 6), (2, 5), (7, 4)  # Vertical edges
    ]

    for edge in edges:
        pt1 = tuple(projected_corners[edge[0]])
        pt2 = tuple(projected_corners[edge[1]])
        cv2.line(image, pt1, pt2, (0, 255, 0), 2)


def get_2d_corner_points_from_3d_bb(cas: robokudo.cas.CAS, object_bb) -> cv2.boundingRect:
    # Create the 2D Boundingbox/ROI based on the OBB
    pc_cam_intrinsics = cas.get(robokudo.cas.CASViews.PC_CAM_INTRINSIC)
    assert (isinstance(pc_cam_intrinsics, o3d.camera.PinholeCameraIntrinsic))
    k = pc_cam_intrinsics.intrinsic_matrix
    corner_points = numpy.asarray(object_bb.get_box_points())
    uvd = corner_points @ k.T
    corner_points_in_2d_x = (uvd[:, 0] / uvd[:, 2]).astype(int)
    corner_points_in_2d_y = (uvd[:, 1] / uvd[:, 2]).astype(int)
    # We have to respect the ratio of the depth and rgb image to properly project back.
    # Invert from RGB-> Depth to Depth->RGB
    color2depth_ratio = cas.get(robokudo.cas.CASViews.COLOR2DEPTH_RATIO)
    depth2color_ratio = (1 / color2depth_ratio[0], 1 / color2depth_ratio[1])
    x_scaled = (corner_points_in_2d_x * depth2color_ratio[0]).astype(int)
    y_scaled = (corner_points_in_2d_y * depth2color_ratio[1]).astype(int)
    corner_points_in_2d_xy = numpy.stack((x_scaled, y_scaled), axis=1)
    return corner_points_in_2d_xy


def get_2d_bounding_rect_from_3d_bb(cas: robokudo.cas.CAS, object_bb) -> cv2.boundingRect:
    """
    Get a cv2.boundingRect which represents the space taken by a open3d boundingbox.
    Perspective projection and color2depth ratio is taken into account.

    :param cas:
    :param object_bb:
    :return: cv2.boundingRect
    """
    corner_points_in_2d_xy = get_2d_corner_points_from_3d_bb(cas, object_bb)
    # 0: x, 1: y, 2: w, 3: h
    return cv2.boundingRect(corner_points_in_2d_xy)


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

    def clamp_bounding_rect(self, bounding_rect, image_width, image_height):
        x, y, w, h = bounding_rect

        # Clamp the x and y values to be within the image boundaries
        x = max(0, min(x, image_width - 1))
        y = max(0, min(y, image_height - 1))

        # Adjust the width and height to ensure the rectangle stays within bounds
        if x + w > image_width:
            w = image_width - x
        if y + h > image_height:
            h = image_height - y

        return x, y, w, h

    def fill_parthood_hypothesis(self, ph: ParthoodHypothesis, object_knowledge: ObjectKnowledge,
                                 transform: npt.NDArray) -> bool:
        """
        Insert into a given ParthoodHypothesis the information that can be extracted from the object knowledge

        :param ph: A ParthoodHypothesis or one of its childs.
        :param object_knowledge:
        :param transform: Transform between cam and parent object
        :return: bool: True if parthood hypothesis could be generated, False otherwise
        """
        ph.name = object_knowledge.name
        ph.source = robokudo.utils.annotator_helper.generate_source_name(self)

        # TODO: Cloud generation. Cut out from whole scene, but also from object pointcloud (if existing)

        obb = get_obb_for_child_object_and_transform(object_knowledge, transform)
        corner_points = get_2d_bounding_rect_from_3d_bb(self.get_cas(), obb)

        image_height = self.get_cas().get(CASViews.COLOR_IMAGE).shape[0]
        image_width = self.get_cas().get(CASViews.COLOR_IMAGE).shape[1]

        # Check if ROI starts out of bounds - In that case, we'll skip this Object Hypothesis
        if corner_points[0] > image_width or corner_points[1] > image_height:
            return False

        # Check if the estimated Width and Height of the BB are even bigger than the image
        if corner_points[2] > image_width or corner_points[3] > image_height:
            return False

        corner_points = self.clamp_bounding_rect(corner_points, image_width=image_width, image_height=image_height)

        roi = robokudo.types.cv.ImageROI()
        roi.roi.pos.x = corner_points[0]
        roi.roi.pos.y = corner_points[1]
        roi.roi.width = corner_points[2]
        roi.roi.height = corner_points[3]
        ph.roi = roi
        # Generate a full mask for now. There shouldn't be too much background on Parthood Images.
        # Otherwise, TODO: look into a precision-mode optimization like in the yolo annotator.
        ph.roi.mask = np.ones((roi.roi.height, roi.roi.width), dtype=np.uint8) * 255
        return True

    def generate_parthood_hypotheses(self, object_knowledge: ObjectKnowledge, transform: npt.NDArray):
        if not BaseObjectKnowledgeBase.has_parthood_childs(object_knowledge):
            return
        annotations = []
        for component in object_knowledge.components:
            pch = ParthoodComponentHypothesis()
            if self.fill_parthood_hypothesis(pch, component, transform):
                annotations.append(pch)

        for feature in object_knowledge.features:
            pfh = ParthoodFeatureHypothesis()
            if self.fill_parthood_hypothesis(pfh, feature, transform):
                annotations.append(pfh)

        return annotations

    def update(self):
        self.load_object_knowledge_base()
        cloud = self.get_cas().get(CASViews.CLOUD)
        color = self.get_cas().get_copy(CASViews.COLOR_IMAGE)

        # Look for objects with classifications and check if we have ObjectKnowledge about them

        object_hypotheses = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)

        object_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        obbs_list = []

        for object_hypothesis in object_hypotheses:
            classification = None
            pose = None

            for annotation in object_hypothesis.annotations:
                # This assumes that we have a proper classification
                # and that it's the first one in the list of annotations
                if (isinstance(annotation, robokudo.types.annotation.Classification)
                        and annotation.classname in self.object_kb.entries
                        and classification is None):
                    classification = annotation
                    continue

                if (isinstance(annotation, robokudo.types.annotation.PoseAnnotation)
                        and pose is None):
                    pose = annotation
                    continue

            if classification and pose:
                self.rk_logger.info(f"Adding information for {classification.classname}")
                object_knowledge = self.object_kb.entries[classification.classname]
                object_transform = robokudo.utils.type_conversion.get_transform_matrix_from_pose_annotation(pose)
                object_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
                object_frame.transform(object_transform)
                obbs = get_obbs_for_object_and_childs(object_knowledge, object_transform)

                draw_wireframe_of_obb_into_image(self.get_cas(), color, obbs[classification.classname])

                for o_key, o_value in obbs.items():
                    get_2d_corner_points_from_3d_bb(self.get_cas(), o_value)
                    obbs_list.append(o_value)

                parthood_annotations = self.generate_parthood_hypotheses(object_knowledge, object_transform)
                object_hypothesis.annotations.extend(parthood_annotations)
                # Also add the annotations to the CAS annotations such that annotators can pick them up
                self.get_cas().annotations.extend(parthood_annotations)

        # t = robokudo.utils.transform.get_transform_matrix(
        #     robokudo.utils.transform.get_rotation_matrix_from_q(
        #         [0.5745206288180745, 0.666488383502241, -0.3599883019817597, 0.31004468090154913]),
        #     numpy.array([0.2020410562464292, -0.10916767217331147, 1.095503650235392])
        # )

        # Visualization has two steps:
        # 1) Visualize the object with the estimated pose
        # 2) Visualize components and features
        # mug_kb = self.object_kb.entries["Mug"]

        visualized_geometries = [cloud, object_frame]
        visualized_geometries.extend(obbs_list)

        self.get_annotator_output_struct().set_geometries(visualized_geometries)
        self.get_annotator_output_struct().set_image(color)

        return py_trees.Status.SUCCESS
