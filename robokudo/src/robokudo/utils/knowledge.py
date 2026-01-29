"""Object knowledge utilities for Robokudo.

This module provides utility functions for working with object knowledge bases
and transforming object representations. It supports:

* Transform matrix generation from object knowledge
* Bounding box calculations
* Object knowledge base loading
* Oriented bounding box generation for objects and their parts

The module integrates with:
* Open3D for geometric operations
* NumPy for numerical computations
* Object knowledge base system
"""

from typing import Dict

import numpy
import numpy.typing as npt
import open3d as o3d

import robokudo.annotators.core
import robokudo.object_knowledge_base
import robokudo.utils.o3d_helper
import robokudo.utils.transform
from robokudo.utils.module_loader import ModuleLoader


def get_quaternion_from_rotation_information(ok: robokudo.object_knowledge_base.ObjectKnowledge) -> list:
    """
    Return a quaternion based on the rotation in ObjectKnowledge, and its type of rotation.
    If the pose type is EULER, then it will be converted to Quaternion beforehand.

    :param ok:
    :return: 4-dim list with Quaternion
    """
    if ok.pose_type == ok.PoseType.EULER:
        rot_matrix = robokudo.utils.transform.get_rotation_matrix_from_euler_angles(ok.orientation_x,
                                                                                    ok.orientation_x,
                                                                                    ok.orientation_z)
        return list(robokudo.utils.transform.get_quaternion_from_rotation_matrix(rot_matrix))
    elif ok.pose_type == ok.PoseType.QUATERNION:
        # Interpret values directly as a quaternion
        return [ok.orientation_x,
                ok.orientation_y,
                ok.orientation_z,
                ok.orientation_w]

    raise Exception("Unknown pose type")


def get_transform_matrix_from_object_knowledge(ok: robokudo.object_knowledge_base.ObjectKnowledge) -> npt.NDArray:
    """Extract transform matrix from object knowledge.

    Creates a 4x4 transformation matrix from the object's position and orientation.

    :param ok: Object knowledge containing pose information
    :type ok: robokudo.object_knowledge_base.ObjectKnowledge
    :return: 4x4 transformation matrix
    :rtype: npt.NDArray
    """
    quaternion = get_quaternion_from_rotation_information(ok)

    return robokudo.utils.transform.get_transform_matrix_from_q(
        quaternion=quaternion,
        translation=[ok.position_x, ok.position_y, ok.position_z]
    )


def get_bb_size_from_object_knowledge(ok: robokudo.object_knowledge_base.ObjectKnowledge) -> npt.NDArray:
    """Extract bounding box dimensions from object knowledge.

    :param ok: Object knowledge containing size information
    :type ok: robokudo.object_knowledge_base.ObjectKnowledge
    :return: Array of [x_size, y_size, z_size]
    :rtype: npt.NDArray
    """
    return numpy.array([ok.x_size, ok.y_size, ok.z_size])


def load_object_knowledge_base(
        annotator: robokudo.annotators.core.BaseAnnotator) -> robokudo.object_knowledge_base.BaseObjectKnowledgeBase:
    """Load object knowledge base from annotator parameters.

    :param annotator: Annotator containing knowledge base parameters
    :type annotator: robokudo.annotators.core.BaseAnnotator
    :return: Loaded object knowledge base
    :rtype: robokudo.object_knowledge_base.BaseObjectKnowledgeBase
    """
    module_loader = ModuleLoader()
    return module_loader.load_object_knowledge_base(
        annotator.descriptor.parameters.object_knowledge_base_ros_package,
        annotator.descriptor.parameters.object_knowledge_base_name)


def get_obb_for_object_and_transform(object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge,
                                     transform: npt.NDArray) \
        -> o3d.geometry.OrientedBoundingBox:
    """Get an OBB only for THIS object and not any descendants.

    :param object_knowledge:
    :type object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge
    :param transform: Transformation matrix describing the position of the object.
                      This is usually used for objects that have been perceived and do not have fixed
                      Position/Orientation information.
    :type transform: npt.NDArray
    :return: A OrientedBoundingbox
    :rtype: o3d.geometry.OrientedBoundingBox
    """
    bb_size = numpy.array([
        object_knowledge.x_size,
        object_knowledge.y_size,
        object_knowledge.z_size
    ])
    return robokudo.utils.o3d_helper.get_obb_from_size_and_transform(bb_size, transform)


def get_obb_for_child_object_and_transform(object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge,
                                           parent_transform: npt.NDArray) \
        -> o3d.geometry.OrientedBoundingBox:
    """Create oriented bounding box for child object.

    Creates an oriented bounding box for a child object by combining its local
    transform with the parent's transform.

    :param object_knowledge: Knowledge about the child object
    :type object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge
    :param parent_transform: 4x4 transformation matrix of parent object
    :type parent_transform: npt.NDArray
    :return: Oriented bounding box for child object
    :rtype: o3d.geometry.OrientedBoundingBox
    """
    object_transform = robokudo.utils.knowledge.get_transform_matrix_from_object_knowledge(object_knowledge)
    object_transform = parent_transform @ object_transform
    object_bb_size = robokudo.utils.knowledge.get_bb_size_from_object_knowledge(object_knowledge)
    object_bb = robokudo.utils.o3d_helper.get_obb_from_size_and_transform(object_bb_size, object_transform)
    object_bb.color = [1.0, 0, 0]

    return object_bb


def get_obbs_for_object_and_childs(object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge,
                                   transform: npt.NDArray) \
        -> Dict[str, o3d.geometry.OrientedBoundingBox]:
    """Create oriented bounding boxes for object and all children.

    Creates oriented bounding boxes for:
    * Main object
    * Component parts
    * Feature parts

    :param object_knowledge: Knowledge about main object and its parts
    :type object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge
    :param transform: 4x4 transformation matrix for main object
    :type transform: npt.NDArray
    :return: Dictionary mapping object names to bounding boxes
    :rtype: Dict[str, o3d.geometry.OrientedBoundingBox]
    """
    obbs = {
        object_knowledge.name: get_obb_for_object_and_transform(object_knowledge, transform)
    }

    for component in object_knowledge.components:
        obbs[component.name] = get_obb_for_child_object_and_transform(component, transform)

    for feature in object_knowledge.features:
        obbs[feature.name] = get_obb_for_child_object_and_transform(feature, transform)

    return obbs
