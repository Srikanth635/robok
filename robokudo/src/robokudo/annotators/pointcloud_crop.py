import copy
import logging
from timeit import default_timer

import cv2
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


class PointcloudCropAnnotator(robokudo.annotators.core.BaseAnnotator):
    """
    Crop a subset of points from a pointcloud data based on min/max X,Y,Z values.
    """
    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.min_x = -2.0
                self.min_y = -2.0
                self.min_z = -9.0
                self.max_x = 2.0
                self.max_y = 2.0
                self.max_z = 3.0

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PointcloudCropAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(PointcloudCropAnnotator, self).__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

    def update(self):
        start_timer = default_timer()

        self.rk_logger.error("POINTCLOUD CROP ERROR")
        self.rk_logger.warning("POINTCLOUD CROP WARNING")
        self.rk_logger.info("POINTCLOUD CROP INFO")
        self.rk_logger.debug("POINTCLOUD CROP DEBUG")

        cloud = self.get_cas().get(CASViews.CLOUD)
        # cloud_organized = self.get_cas().get(CASViews.CLOUD_ORGANIZED)
        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        pc_cam_intrinsics = self.get_cas().get(CASViews.PC_CAM_INTRINSIC)
        color2depth_ratio = self.get_cas().get(CASViews.COLOR2DEPTH_RATIO)

        assert (isinstance(cloud, o3d.geometry.PointCloud))
        # assert(isinstance(cloud_organized, o3d.geometry.PointCloud))
        abb = o3d.geometry.AxisAlignedBoundingBox(
            [self.descriptor.parameters.min_x,
             self.descriptor.parameters.min_y,
             self.descriptor.parameters.min_z, ],
            [self.descriptor.parameters.max_x,
             self.descriptor.parameters.max_y,
             self.descriptor.parameters.max_z, ]
        )
        cropped_cloud = cloud.crop(abb)
        # cropped_cloud_organized = cloud_organized.crop(abb)
        assert (isinstance(cropped_cloud, o3d.geometry.PointCloud))

        self.get_cas().set_ref(CASViews.CLOUD, cropped_cloud)
        self.get_annotator_output_struct().set_geometries(cropped_cloud)

        mask_scale = 1.0 / color2depth_ratio[0]
        mask = get_mask_from_pointcloud(cropped_cloud, self.color, pc_cam_intrinsics, mask_scale_factor=mask_scale, crop_to_ref=True)
        combined_mask_color = cv2.addWeighted(self.color, 0.5, mask, 0.5, 0)
        self.get_annotator_output_struct().set_image(combined_mask_color)

        # plt.cla()
        # plt.imshow(mask)
        # plt.pause(0.1)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
