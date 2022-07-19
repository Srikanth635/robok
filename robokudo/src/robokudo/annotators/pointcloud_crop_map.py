import copy
from timeit import default_timer

import cv2
import open3d.cuda.pybind.geometry
import py_trees
from matplotlib import pyplot as plt

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
from robokudo.cas import CASViews
import open3d as o3d
import numpy

# from line_profiler_pycharm import profile
from robokudo.utils.o3d_helper import get_mask_from_pointcloud


class PointcloudCropMapAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Exploit the camera transformation to segment points in the world relative to the world frame.
    This would allow you to segment always the same region of the world instead of calculating everything
    in camera coordinates.
    @Deprecated Use pointcloud_crop with the corresponding instead of this annotator."""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.min_x = -1.5
                self.min_y = -0.0
                self.min_z = -9.0
                self.max_x = 1.0
                self.max_y = 4.0
                self.max_z = 3.0

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PointcloudCropMapAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(PointcloudCropMapAnnotator, self).__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

    def update(self):
        start_timer = default_timer()
        try:
            cam_to_world_transform = self.get_cas().get(CASViews.VIEWPOINT_CAM_TO_WORLD)
        except:
            self.rk_logger.warning("Couldn't find viewpoint in the CAS")
            return py_trees.Status.FAILURE

        assert (isinstance(cam_to_world_transform, robokudo.types.tf.StampedTransform))

        cloud = self.get_cas().get(CASViews.CLOUD)
        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)

        assert (isinstance(cloud, o3d.geometry.PointCloud))
        cloud_in_map = copy.deepcopy(cloud)
        t = robokudo.utils.transform.get_transform_matrix_from_q(cam_to_world_transform.rotation,
                                                                 cam_to_world_transform.translation)
        cloud_in_map.transform(t)

        abb = open3d.geometry.AxisAlignedBoundingBox(
            [self.descriptor.parameters.min_x,
             self.descriptor.parameters.min_y,
             self.descriptor.parameters.min_z, ],
            [self.descriptor.parameters.max_x,
             self.descriptor.parameters.max_y,
             self.descriptor.parameters.max_z, ]
        )
        cropped_cloud = cloud_in_map.crop(abb)
        assert (isinstance(cropped_cloud, o3d.geometry.PointCloud))

        # After cropping, transform the cloud back to camera coordinates
        t_world_to_cam = numpy.linalg.inv(t)
        cropped_cloud = cropped_cloud.transform(t_world_to_cam)

        self.get_cas().set_ref(CASViews.CLOUD, cropped_cloud)
        self.get_annotator_output_struct().set_geometries(cropped_cloud)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
