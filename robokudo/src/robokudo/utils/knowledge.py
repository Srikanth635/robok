import numpy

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
