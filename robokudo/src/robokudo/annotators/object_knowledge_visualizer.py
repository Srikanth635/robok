import copy
import py_trees
import numpy
import open3d as o3d

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
from robokudo.cas import CASViews
import robokudo.types.tf
from robokudo.utils.o3d_helper import get_mask_from_pointcloud
import robokudo.utils.transform


class ObjectKnowledgeVisualizer(robokudo.annotators.core.BaseAnnotator):
    """
    This annotator shows the reference frame of an object and its components/features.
    """

    def __init__(self, name="ObjectKnowledgeVisualizer"):
        super().__init__(name)

    def update(self):
        cloud = self.get_cas().get(CASViews.CLOUD)
        object_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        t = robokudo.utils.transform.get_transform_matrix(
            robokudo.utils.transform.get_rotation_matrix_from_q(
                [0.5745206288180745, 0.666488383502241, -0.3599883019817597, 0.31004468090154913]),
            numpy.array([0.2020410562464292, -0.10916767217331147, 1.095503650235392])
        )
        object_frame.transform(t)

        geometries = [
            {"name": "World frame", "geometry": object_frame},
            {"name": "Cloud", "geometry": cloud},
        ]
        self.get_annotator_output_struct().set_geometries(geometries)

        return py_trees.Status.SUCCESS
