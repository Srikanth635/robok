import copy
from timeit import default_timer

import cv2
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
from robokudo.cas import CASViews
import open3d as o3d


class ImagePreprocessorAnnotator(robokudo.annotators.core.BaseAnnotator):
    class ViewMode:
        color = 1
        depth = 2

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.depth_trunc = 9.0  # distance parameter used in the cloud creation. Larger dists will be discarded.

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="ImagePreprocessor", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(ImagePreprocessorAnnotator, self).__init__(name, descriptor)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None
        self.depth = None

        self.display_mode = self.ViewMode.color

    def update(self):
        start_timer = default_timer()

        self.depth = self.get_cas().get(CASViews.DEPTH_IMAGE)
        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        self.cam_info       = self.get_cas().get(CASViews.CAM_INFO)
        self.cam_intrinsics = copy.deepcopy(self.get_cas().get(CASViews.CAM_INTRINSIC))

        self.color2depth_ratio = self.get_cas().get(CASViews.COLOR2DEPTH_RATIO)

        if self.display_mode == self.ViewMode.depth:
            self.get_annotator_output_struct().set_image(self.depth)
        else:
            self.get_annotator_output_struct().set_image(self.color)

        if not self.color2depth_ratio:
            self.logger.error("No color to depth ratio set by your camera driver! Can't preprocess.")
            self.feedback_message = f'Missing color to depth ratio'
            return py_trees.Status.FAILURE

        # resized_color = cv2.resize(self.color, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_NEAREST)
        if self.color2depth_ratio == (1, 1):
            resized_color = self.color
        else:
            c2d_ratio_x = self.color2depth_ratio[0]
            c2d_ratio_y = self.color2depth_ratio[1]
            resized_color = cv2.resize(self.color, None,
                                       fx=c2d_ratio_x,
                                       fy=c2d_ratio_y, interpolation=cv2.INTER_NEAREST)

            width = int(self.cam_intrinsics.width * c2d_ratio_x)
            height = int(self.cam_intrinsics.height * c2d_ratio_y)
            fx = self.cam_intrinsics.intrinsic_matrix[0][0] * c2d_ratio_x
            cx = self.cam_intrinsics.intrinsic_matrix[0][2] * c2d_ratio_x
            fy = self.cam_intrinsics.intrinsic_matrix[1][1] * c2d_ratio_y
            cy = self.cam_intrinsics.intrinsic_matrix[1][2] * c2d_ratio_y
            self.cam_intrinsics.set_intrinsics(width, height, fx, fy, cx, cy)

        # o3d expects color images in RGB order
        color_rgb = cv2.cvtColor(resized_color, cv2.COLOR_BGR2RGB)
        o3d_color = o3d.geometry.Image(color_rgb)
        o3d_depth = o3d.geometry.Image(self.depth)
        rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d_color, o3d_depth,
                                                                        convert_rgb_to_intensity=False,
                                                                        depth_trunc=self.descriptor.parameters.depth_trunc)
        # cloud_organized = o3d.geometry.PointCloud.create_from_rgbd_image(
        #     rgbd_image,
        #     o3d.camera.PinholeCameraIntrinsic(
        #         o3d.camera.PinholeCameraIntrinsicParameters.PrimeSenseDefault),
        #     project_valid_depth_only=False)  # make the cloud organized

        cloud = o3d.geometry.PointCloud.create_from_rgbd_image(
            rgbd_image,
            # self.cam_intrinsics)
            o3d.camera.PinholeCameraIntrinsic(
                o3d.camera.PinholeCameraIntrinsicParameters.PrimeSenseDefault))

        self.get_cas().set_ref(CASViews.CLOUD, cloud)
        # self.get_cas().set_ref(CASViews.CLOUD_ORGANIZED, cloud_organized)
        self.get_annotator_output_struct().set_geometries(cloud)  # the visualizer can only show non-NaN pointclouds

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS

    def key_callback(self, key):
        if key == ord('1'):
            self.display_mode = self.ViewMode.color
        if key == ord('2'):
            self.display_mode = self.ViewMode.depth
