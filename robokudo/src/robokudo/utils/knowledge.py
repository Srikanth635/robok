import numpy
import open3d as o3d
import numpy.typing as npt
from typing import Dict

import robokudo.annotators.core
import robokudo.object_knowledge_base
import robokudo.utils.transform
from robokudo.utils.module_loader import ModuleLoader


def get_transform_matrix_from_object_knowledge(ok: robokudo.object_knowledge_base.ObjectKnowledge):
    return robokudo.utils.transform.get_transform_matrix_from_q(
        quaternion=[ok.orientation_x, ok.orientation_y, ok.orientation_z, ok.orientation_w],
        translation=[ok.position_x, ok.position_y, ok.position_z]
    )


def get_bb_size_from_object_knowledge(ok: robokudo.object_knowledge_base.ObjectKnowledge):
    return numpy.array([ok.x_size, ok.y_size, ok.z_size])


def load_object_knowledge_base(
        annotator: robokudo.annotators.core.BaseAnnotator) -> robokudo.object_knowledge_base.BaseObjectKnowledgeBase:
    module_loader = ModuleLoader()
    return module_loader.load_object_knowledge_base(
        annotator.descriptor.parameters.object_knowledge_base_ros_package,
        annotator.descriptor.parameters.object_knowledge_base_name)


def get_obb_for_object_and_transform(object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge, transform: npt.NDArray) \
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
    return robokudo.utils.o3d_helper.get_obb_from_size_and_transform(mug_bb_size, transform)


def get_obb_for_child_object_and_transform(object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge, parent_transform: npt.NDArray) \
        -> o3d.geometry.OrientedBoundingBox:
    object_transform = robokudo.utils.knowledge.get_transform_matrix_from_object_knowledge(object_knowledge)
    object_transform = parent_transform @ object_transform
    object_bb_size = robokudo.utils.knowledge.get_bb_size_from_object_knowledge(object_knowledge)
    object_bb = robokudo.utils.o3d_helper.get_obb_from_size_and_transform(object_bb_size, object_transform)
    object_bb.color = [1.0, 0, 0]

    return object_bb


def get_obbs_for_object_and_childs(object_knowledge: robokudo.object_knowledge_base.ObjectKnowledge, transform: npt.NDArray) \
        -> Dict[str, o3d.geometry.OrientedBoundingBox]:
    obbs = {
        object_knowledge.name: get_obb_for_object_and_transform(object_knowledge, transform)
    }

    for component in object_knowledge.components:
        obbs[component.name] = get_obb_for_child_object_and_transform(component, transform)

    for feature in object_knowledge.features:
        obbs[feature.name] = get_obb_for_child_object_and_transform(feature, transform)

    return obbs
