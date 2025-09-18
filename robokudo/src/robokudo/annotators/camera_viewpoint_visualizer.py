import numpy
import open3d as o3d
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.tf
from robokudo.cas import CASViews
from robokudo.utils.o3d_helper import get_mask_from_pointcloud


class CameraViewpointVisualizer(robokudo.annotators.core.BaseAnnotator):
    """
    This annotator shows the reference frame that might be set in the viewpoint.
    For example a /map frame.

    It will return failure if the viewpoint can't be found in the CAS.
    """

    def __init__(self, name="CameraViewpointVisualizer"):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        try:
            cam_to_world_transform = self.get_cas().get(CASViews.VIEWPOINT_CAM_TO_WORLD)
        except:
            self.rk_logger.warning("Couldn't find viewpoint in the CAS")
            return py_trees.common.Status.FAILURE

        assert (isinstance(cam_to_world_transform, robokudo.types.tf.StampedTransform))

        cloud = self.get_cas().get(CASViews.CLOUD)
        world_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        t = robokudo.utils.transform.get_transform_matrix_from_q(cam_to_world_transform.rotation,
                                                                 cam_to_world_transform.translation)
        t = numpy.linalg.inv(t)
        world_frame.transform(t)

        geometries = [
            {"name": "World frame", "geometry": world_frame},
            {"name": "Cloud", "geometry": cloud},
        ]
        self.get_annotator_output_struct().set_geometries(geometries)

        return py_trees.common.Status.SUCCESS
