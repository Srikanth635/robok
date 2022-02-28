import copy
from timeit import default_timer

import cv2
import open3d.cuda.pybind.geometry
import py_trees
from matplotlib import pyplot as plt

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
from robokudo_bt.cas import CASViews
import open3d as o3d
import numpy

# from line_profiler_pycharm import profile
from robokudo_bt.utils.o3d_helper import get_mask_from_pointcloud


class PointcloudCropAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    class Descriptor(robokudo_bt.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.min_x = -2.0
                self.min_y = -2.0
                self.min_z = -9.0
                self.max_x =  2.0
                self.max_y =  2.0
                self.max_z =  3.0

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PointcloudCropAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(PointcloudCropAnnotator, self).__init__(name, descriptor)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        cloud_organized = self.get_cas().get(CASViews.CLOUD_ORGANIZED)
        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)

        assert(isinstance(cloud, o3d.geometry.PointCloud))
        assert(isinstance(cloud_organized, o3d.geometry.PointCloud))
        abb = open3d.geometry.AxisAlignedBoundingBox(
            [self.descriptor.parameters.min_x,
             self.descriptor.parameters.min_y,
             self.descriptor.parameters.min_z,],
            [self.descriptor.parameters.max_x,
             self.descriptor.parameters.max_y,
             self.descriptor.parameters.max_z,]
            )
        cropped_cloud = cloud.crop(abb)
        cropped_cloud_organized = cloud_organized.crop(abb)
        assert(isinstance(cropped_cloud, o3d.geometry.PointCloud))

        self.get_cas().set_ref(CASViews.CLOUD, cropped_cloud)
        mask = get_mask_from_pointcloud(cropped_cloud, self.color, mask_scale_factor=2.0, crop_to_ref=True)
        self.get_annotator_output_struct().set_geometries(cropped_cloud)

        combined_mask_color = cv2.addWeighted(self.color, 0.5, mask, 0.5,0)
        self.get_annotator_output_struct().set_image(combined_mask_color)

        # plt.cla()
        # plt.imshow(mask)
        # plt.pause(0.1)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS

    # def get_mask_from_pointcloud(self, input_cloud, ref_image, mask_scale_factor=None, crop_to_ref=None):
    #     """
    #     Generate a binary mask image by projecting the input_cloud to the ref_image mask
    #
    #     :param input_cloud: 3d points which should be projected to the result maskimage
    #     :param ref_image: A reference image for the dimensionality of the mask
    #     :param mask_scale_factor: If your color and depth image size mismatch, l
    #     you might have to scale your depth-based mask image to the dimensions of your color image.
    #     Please provide that factor here. Example: Kinect has 1280x images were as the depth images are only 640x .
    #     This would require a scale factor of 2.0
    #     :param crop_to_ref: This is usually set to True, if mask_scale_factor has been set. Crop the result of the scale
    #     operation to the size of ref_image (0:height) and (0:width)
    #     :return: A binary mask image for OpenCV
    #     """
    #     K = numpy.asarray(o3d.camera.PinholeCameraIntrinsic(
    #         o3d.camera.PinholeCameraIntrinsicParameters.PrimeSenseDefault).intrinsic_matrix)
    #     cropped_3d_points = numpy.asarray(input_cloud.points)
    #     uvd = cropped_3d_points @ K.T
    #     cropped_x = (uvd[:, 0] / uvd[:, 2]).astype(int)
    #     cropped_y = (uvd[:, 1] / uvd[:, 2]).astype(int)
    #     height, width, d = ref_image.shape
    #     mask = numpy.zeros((height, width, d), numpy.uint8)
    #     mask[cropped_y, cropped_x] = (255, 255, 255)
    #
    #     if mask_scale_factor:
    #         mask = cv2.resize(mask, None, fx=mask_scale_factor, fy=mask_scale_factor, interpolation=cv2.INTER_NEAREST)
    #
    #     if crop_to_ref:
    #         mask = mask[0: height, 0: width]
    #
    #     return mask
