"""Point cloud cropping in world coordinates.

This module provides an annotator for:

* Cropping point clouds in world coordinate frame
* Handling camera-to-world transformations
* Supporting consistent spatial segmentation
* Transforming results back to camera frame

.. warning::
   This annotator is deprecated. Use pointcloud_crop with relative_to_world=True instead.
"""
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
from warnings import deprecated


@deprecated(reason="Use pointcloud_crop with relative_to_world=True instead.")
class PointcloudCropMapAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Point cloud cropping in world coordinates.
    
    This annotator:
    
    * Transforms point cloud to world frame
    * Crops using axis-aligned bounding box
    * Transforms cropped cloud back to camera frame
    * Segments consistent world regions
    
    .. warning::
       Deprecated: Use pointcloud_crop with relative_to_world=True instead.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        """Configuration descriptor for world-frame point cloud cropping."""

        class Parameters:
            """Parameters for configuring world-frame cropping.

            Bounding box parameters in world coordinates:
            
            :ivar min_x: Minimum X coordinate, defaults to -1.5
            :type min_x: float
            :ivar min_y: Minimum Y coordinate, defaults to 0.0
            :type min_y: float
            :ivar min_z: Minimum Z coordinate, defaults to -9.0
            :type min_z: float
            :ivar max_x: Maximum X coordinate, defaults to 1.0
            :type max_x: float
            :ivar max_y: Maximum Y coordinate, defaults to 4.0
            :type max_y: float
            :ivar max_z: Maximum Z coordinate, defaults to 3.0
            :type max_z: float
            """
            def __init__(self):
                self.min_x = -1.5
                self.min_y = -0.0
                self.min_z = -9.0
                self.max_x = 1.0
                self.max_y = 4.0
                self.max_z = 3.0

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PointcloudCropMapAnnotator", descriptor=Descriptor()):
        """Initialize the world-frame point cloud cropper.

        :param name: Name of this annotator instance, defaults to "PointcloudCropMapAnnotator"
        :type name: str, optional
        :param descriptor: Configuration descriptor, defaults to Descriptor()
        :type descriptor: PointcloudCropMapAnnotator.Descriptor, optional
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

    def update(self):
        """Process and crop point cloud in world coordinates.

        The method:
        
        * Gets camera-to-world transform from CAS
        * Transforms point cloud to world frame
        * Crops using axis-aligned bounding box
        * Transforms cropped cloud back to camera frame
        * Updates CAS with cropped cloud
        
        :return: SUCCESS after processing, FAILURE if transform not found
        :rtype: py_trees.Status
        """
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
