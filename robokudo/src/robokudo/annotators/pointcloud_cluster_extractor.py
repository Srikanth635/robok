import copy
from queue import Queue
from timeit import default_timer
from rclpy.logging import get_logger
import threading
import cv2
import numpy
import numpy as np
import open3d as o3d
import py_trees
import rclpy
from rclpy.node import Node
from semantic_world.prefixed_name import PrefixedName

from robokudo.world import world, root
from semantic_world.world_entity import Body
from semantic_world.connections import Connection6DoF
from semantic_world.geometry import Box, TransformationMatrix, Scale

from matplotlib import pyplot as plt
from scipy.spatial.transform import Rotation as R

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
import robokudo.types.cv
import robokudo.types.scene
import robokudo.utils.annotator_helper
import robokudo.utils.o3d_helper
import robokudo.utils.transform
import robokudo.utils.error_handling
from robokudo.cas import CASViews

DILATION_KERNEL = np.ones((3, 3), np.uint8)


def generate_roi_with_mask_from_points(image_height: int, image_width: int,
                                       pc_cam_intrinsics: o3d.camera.PinholeCameraIntrinsic,
                                       cloud: o3d.geometry.PointCloud,
                                       color2depth_ratio=(1, 1)) -> (robokudo.types.cv.ImageROI, numpy.ndarray):
    # TODO: Use robokudo.utils.o3d_helper.get_mask_from_pointcloud

    # Project 3D points to image plane for ROI generation
    # This will project the matched points into the full-size input image
    k = pc_cam_intrinsics.intrinsic_matrix
    cropped_3d_points = numpy.asarray(cloud.points)
    uvd = cropped_3d_points @ k.T
    x = (uvd[:, 0] / uvd[:, 2]).astype(int)
    y = (uvd[:, 1] / uvd[:, 2]).astype(int)

    # We have to respect the ratio of the depth and rgb image to properly project back.
    # Invert from RGB-> Depth to Depth->RGB
    depth2color_ratio = (1 / color2depth_ratio[0], 1 / color2depth_ratio[1])
    x_scaled = (x * depth2color_ratio[0]).astype(int)
    y_scaled = (y * depth2color_ratio[1]).astype(int)

    full_mask = numpy.zeros((image_height, image_width), numpy.uint8)
    full_mask[y_scaled, x_scaled] = 255
    roi = robokudo.types.cv.ImageROI()
    roi.roi.pos.x = x_scaled.min()
    roi.roi.pos.y = y_scaled.min()
    roi.roi.width = x_scaled.max() - x_scaled.min()
    roi.roi.height = y_scaled.max() - y_scaled.min()

    roi.mask = full_mask[roi.roi.pos.y: roi.roi.pos.y + roi.roi.height,
               roi.roi.pos.x: roi.roi.pos.x + roi.roi.width]
    roi.mask = cv2.dilate(roi.mask, DILATION_KERNEL, iterations=1)

    return (roi, full_mask)


def cluster_points(input_cloud: o3d.geometry.PointCloud, eps: float, min_points: int,
                   rk_logger: rclpy.logging.get_logger('rk_logger')) -> list:
    # Only print progress of DBSCAN when in logging level DEBUG
    if rk_logger.get_effective_level() < rclpy.logging.LoggingSeverity.DEBUG:
        print_progress = True
    else:
        print_progress = False
    labels = numpy.array(
        input_cloud.cluster_dbscan(eps=eps, min_points=min_points, print_progress=print_progress))

    max_label = labels.max()
    rk_logger.debug(f"point cloud has {max_label + 1} clusters")
    all_cluster_indices = []
    # DBScan returns label==-1 for all points that appear to be noise
    # This will be ignored
    for val in range(0, labels.max() + 1):
        cluster_indices = numpy.where(labels == val)[0]
        all_cluster_indices.append(cluster_indices)

    return all_cluster_indices


class PointCloudClusterExtractor(robokudo.annotators.core.ThreadedAnnotator):
    """
    Annotator for object detection.
    The main idea is to look for the Plane annotation in the CAS extract the points that belong to the plane,
    constructs an oriented bounding box around it, pull it up to create volume above the plane and
    then extract all the inlier points. After that, a clustering process is executed
    and each cluster is annotated in the CAS.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.dbscan_min_cluster_count = 90  # TODO why this is sensitive?
                self.min_cluster_count = 1000
                self.min_on_plane_point_count = 90
                self.eps = 0.04  # Density/"Distance" parameter that is used to find neighbouring points.

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PointCloudClusterExtractor", descriptor=Descriptor()):
        super().__init__(name, descriptor)


    def points_and_indices_from_plane(self, plane_model: robokudo.types.annotation.Plane,
                                      cloud: o3d.geometry.PointCloud) -> tuple:
        """
        Based on an input cloud and a plane model, extract all the points that are above that plane in the input cloud.
        Returns various data structures for further analysis and visualization.

        :param plane_model:
        :param cloud:
        :return: A tuple consisting of:
            plane_obb = The OBB around the points belonging to the plane_model in cloud
            on_plane_obb = The OBB put above plane_obb, with the same width and depth, but extended upwards
            on_plane_cloud = Points found in on_plane_obb
            on_plane_cloud_indices = Indices of Points found in on_plane_obb
            outlier_cloud = All points that do not belong to the plane/table itself.
        """

        plane_model = plane_model[0]
        plane_cloud = cloud.select_by_index(plane_model.inliers)

        # This cloud will contain everything that doesn't belong to the plane
        # cloud and was in the analysis of the PlaneAnnotation.
        outlier_cloud = cloud.select_by_index(plane_model.inliers, invert=True)
        plane_obb = plane_cloud.get_oriented_bounding_box()
        assert (isinstance(plane_obb, o3d.geometry.OrientedBoundingBox))

        # Do we need to fix the Plane OBB orientation?
        # The normal should point 'up' from the detected plane
        vec_plane_obb_normal = np.matmul(numpy.array([0, 0, 1]),
                                         plane_obb.R)  # transform normal vector with plane rotation
        # Dot product between the vector pointing to the plane center from 0,0,0 and the plane obb normal
        val = np.dot(plane_obb.center, vec_plane_obb_normal)
        # print(f"Dot product between VP and Plane OBB Normal: {val}")
        if val > 0:
            # fix the OBB orientation. It is pointing downwards now
            # Rotate by 180 deg around X
            rotation = R.from_euler('x', np.radians(180)).as_matrix()
            new_obb_rotation = np.matmul(plane_obb.R, rotation)
            plane_obb.R = new_obb_rotation

        # ------------------------------------------------
        # Plane OBB should be good now (normal points up)
        # Begin the actual segmentation

        # Construct OBB which is used to segment objects on the plane
        # We need to transform it so that it is on top of the found plane
        above_plane_obb = o3d.geometry.OrientedBoundingBox()
        above_plane_obb.extent = numpy.array([plane_obb.extent[0], plane_obb.extent[1], 0.8])

        on_plane_obb = robokudo.utils.o3d_helper.put_obb_on_target_obb(above_plane_obb, plane_obb)
        on_plane_cloud = outlier_cloud.crop(on_plane_obb)
        on_plane_cloud_indices = on_plane_obb.get_point_indices_within_bounding_box(outlier_cloud.points)
        assert (isinstance(on_plane_cloud, o3d.geometry.PointCloud))
        on_plane_point_count = len(on_plane_cloud.points)
        if on_plane_point_count < self.descriptor.parameters.min_on_plane_point_count:
            self.feedback_message = f"above plane point cloud has not enough " \
                                    f"points ({self.descriptor.parameters.on_plane_point_count} " \
                                    f"< {self.descriptor.parameters.min_on_plane_point_count}). Skipping"
            raise Exception(self.feedback_message)

        return plane_obb, on_plane_obb, on_plane_cloud, on_plane_cloud_indices, outlier_cloud



    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def compute(self):

        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        color2depth_ratio = self.get_cas().get(CASViews.COLOR2DEPTH_RATIO)
        pc_cam_intrinsics = self.get_cas().get(CASViews.PC_CAM_INTRINSIC)
        assert (isinstance(pc_cam_intrinsics, o3d.camera.PinholeCameraIntrinsic))

        color = self.get_cas().get(CASViews.COLOR_IMAGE)
        height, width, d = color.shape
        vis_mask = numpy.zeros((height, width), numpy.uint8)
        cas = self.get_cas()
        plane_model = self.get_cas().filter_annotations_by_type(robokudo.types.annotation.Plane)
        if plane_model is None or plane_model == []:
            self.feedback_message = "No plane model in CAS. Aborting."
            raise Exception(self.feedback_message)

        # Segment the pointcloud first. Get the points inside the volume above the given plane and related variables
        plane_obb, on_plane_obb, on_plane_cloud, on_plane_cloud_indices, outlier_cloud = \
            self.points_and_indices_from_plane(plane_model=plane_model, cloud=cloud)

        # Cluster the points above the plane to get a list of point indices for each cluster
        all_cluster_indices = cluster_points(input_cloud=on_plane_cloud, eps=self.descriptor.parameters.eps,
                                             min_points=self.descriptor.parameters.dbscan_min_cluster_count,
                                             rk_logger=self.rk_logger)

        cmap = plt.get_cmap("tab20")
        clusters = {}
        all_vis_clouds = []
        object_hypotheses = []
        cluster_idx = 0
        for cluster_indices in all_cluster_indices:
            if len(cluster_indices) < self.descriptor.parameters.min_cluster_count:
                self.rk_logger.debug(f"Skipping cluster {cluster_idx} with {len(cluster_indices)} points")
                continue

            # Work the indices back from our crop towards our original pointcloud
            # This will allow us to reference the full Cloud in the CAS
            # directly and we don't need to store partial pointclouds
            cluster_indices_in_outlier_cloud = numpy.take(on_plane_cloud_indices, cluster_indices)
            cluster_cloud = outlier_cloud.select_by_index(list(cluster_indices_in_outlier_cloud))

            clusters[cluster_idx] = {
                'cloud': cluster_cloud,
                'vis_cloud': copy.deepcopy(cluster_cloud)
            }

            clusters[cluster_idx]['vis_cloud'].paint_uniform_color(
                cmap.colors[(cluster_idx % 20)])  # limit to 0-19 range due to map size
            all_vis_clouds.append(clusters[cluster_idx]['vis_cloud'])

            self.rk_logger.debug(f"Extracted cluster {cluster_idx} with {len(cluster_cloud.points)} points")

            # Add each cluster to CAS
            object_hypothesis = robokudo.types.scene.ObjectHypothesis()
            object_hypothesis.source = self.name
            object_hypothesis.points = cluster_cloud
            object_hypothesis.point_indices = [cluster_indices_in_outlier_cloud]


            object_hypothesis.id = cluster_idx
            (object_hypothesis.roi, full_mask_cluster) = \
                generate_roi_with_mask_from_points(image_height=height, image_width=width,
                                                   pc_cam_intrinsics=pc_cam_intrinsics,
                                                   cloud=cluster_cloud,
                                                   color2depth_ratio=color2depth_ratio)
            # Add the image pixel belonging to the cluster to the mask containing all found objects
            vis_mask[full_mask_cluster == 255] = 255

            # TODO: Is there any way around only adding an object once? Should a new world be created on each pipeline run?
            try:
                world.get_body_by_name(PrefixedName(f"{object_hypothesis.id}", prefix=self.name))
            except KeyError:
                oh_body = Body(name=PrefixedName(f"{object_hypothesis.id}", prefix=self.name), collision=[
                    Box(origin=TransformationMatrix.from_xyz_rpy(), scale=Scale(0.25, 0.25, 0.25))])

                with world.modify_world():
                    world.add_body(oh_body)
                    c_root_plane = Connection6DoF(parent=root, child=oh_body, _world=world)
                    world.add_connection(c_root_plane)

            self.get_cas().annotations.append(object_hypothesis)
            object_hypotheses.append(object_hypothesis)
            cluster_idx += 1

        if len(object_hypotheses) == 0:
            self.get_logger().warning(f"No Clusters have been found.")
            end_timer = default_timer()
            self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
            return py_trees.common.Status.FAILURE

        ##### Visualization
        # 3D
        visualization_cloud = robokudo.utils.o3d_helper.concatenate_clouds(all_vis_clouds)

        plane_normal = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        t = robokudo.utils.transform.get_transform_matrix(plane_obb.R, plane_obb.center)
        plane_normal.transform(t)

        x = [
            {"name": "Visualization cloud PCE", "geometry": visualization_cloud},
            {"name": "Plane OBB", "geometry": plane_obb},
            {"name": "Plane Normal", "geometry": plane_normal},
            {"name": "On Plane OBB", "geometry": on_plane_obb},
        ]

        self.get_annotator_output_struct().set_geometries(x)

        vis_mask = cv2.dilate(vis_mask, DILATION_KERNEL, iterations=1)
        # make mask a 3 channel mask in order to make it work with addWeighted
        mask3d = np.stack((vis_mask, vis_mask, vis_mask), axis=2)

        # Overlay the mask with the input RGB image
        visualization_img = cv2.addWeighted(color, 0.5, mask3d, 0.5, 0)
        robokudo.utils.annotator_helper. \
            draw_bounding_boxes_from_object_hypotheses(visualization_img,
                                                       object_hypotheses,
                                                       lambda oh: f"ROI-{oh.id}({len(oh.points.points)})")

        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS


class NaivePointCloudClusterExtractor(robokudo.annotators.core.ThreadedAnnotator):
    """
    Annotator for object detection. Simply takes an input cloud and clusters it.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.dbscan_min_cluster_count = 90  # TODO why this is sensitive?
                self.min_cluster_count = 1000
                self.min_on_plane_point_count = 90
                self.eps = 0.04  # Density/"Distance" parameter that is used to find neighbouring points.

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="NaivePointCloudClusterExtractor", descriptor=Descriptor()):
        super().__init__(name, descriptor)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def compute(self):

        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        color2depth_ratio = self.get_cas().get(CASViews.COLOR2DEPTH_RATIO)
        pc_cam_intrinsics = self.get_cas().get(CASViews.PC_CAM_INTRINSIC)
        assert (isinstance(pc_cam_intrinsics, o3d.camera.PinholeCameraIntrinsic))

        color = self.get_cas().get(CASViews.COLOR_IMAGE)
        height, width, d = color.shape
        vis_mask = numpy.zeros((height, width), numpy.uint8)

        if len(cloud.points) == 0:
            self.feedback_message = "Input cloud is empty - Can't compute clustering"
            raise Exception("Input cloud is empty - Can't compute clustering")

        # Cluster the points above the plane to get a list of point indices for each cluster
        all_cluster_indices = cluster_points(input_cloud=cloud, eps=self.descriptor.parameters.eps,
                                             min_points=self.descriptor.parameters.dbscan_min_cluster_count,
                                             logger=self.get_logger())

        cmap = plt.get_cmap("tab20")
        clusters = {}
        all_vis_clouds = []
        object_hypotheses = []
        cluster_idx = 0
        for cluster_indices in all_cluster_indices:
            if len(cluster_indices) < self.descriptor.parameters.min_cluster_count:
                self.get_logger().debug(f"Skipping cluster {cluster_idx} with {len(cluster_indices)} points")
                continue

            cluster_cloud = cloud.select_by_index(list(cluster_indices))

            clusters[cluster_idx] = {
                'cloud': cluster_cloud,
                'vis_cloud': copy.deepcopy(cluster_cloud)
            }

            clusters[cluster_idx]['vis_cloud'].paint_uniform_color(
                cmap.colors[(cluster_idx % 20)])  # limit to 0-19 range due to map size
            all_vis_clouds.append(clusters[cluster_idx]['vis_cloud'])

            self.get_logger().debug(f"Extracted cluster {cluster_idx} with {len(cluster_cloud.points)} points")

            # Add each cluster to CAS
            object_hypothesis = robokudo.types.scene.ObjectHypothesis()
            object_hypothesis.source = self.name
            object_hypothesis.points = cluster_cloud
            object_hypothesis.point_indices = [cluster_indices]

            object_hypothesis.id = cluster_idx
            (object_hypothesis.roi, full_mask_cluster) = \
                generate_roi_with_mask_from_points(image_height=height, image_width=width,
                                                   pc_cam_intrinsics=pc_cam_intrinsics,
                                                   cloud=cluster_cloud,
                                                   color2depth_ratio=color2depth_ratio)
            # Add the image pixel belonging to the cluster to the mask containing all found objects
            vis_mask[full_mask_cluster == 255] = 255

            self.get_cas().annotations.append(object_hypothesis)
            object_hypotheses.append(object_hypothesis)
            cluster_idx += 1

        if len(object_hypotheses) == 0:
            self.get_logger().warning(f"No Clusters have been found.")
            end_timer = default_timer()
            self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
            return py_trees.Status.FAILURE

        ##### Visualization
        # 3D
        visualization_cloud = robokudo.utils.o3d_helper.concatenate_clouds(all_vis_clouds)

        x = [
            {"name": "Visualization cloud PCE", "geometry": visualization_cloud},
        ]

        self.get_annotator_output_struct().set_geometries(x)

        vis_mask = cv2.dilate(vis_mask, DILATION_KERNEL, iterations=1)
        # make mask a 3 channel mask in order to make it work with addWeighted
        mask3d = np.stack((vis_mask, vis_mask, vis_mask), axis=2)

        # Overlay the mask with the input RGB image
        visualization_img = cv2.addWeighted(color, 0.5, mask3d, 0.5, 0)
        robokudo.utils.annotator_helper. \
            draw_bounding_boxes_from_object_hypotheses(visualization_img,
                                                       object_hypotheses,
                                                       lambda oh: f"ROI-{oh.id}({len(oh.points.points)})")

        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS
"""ROS1 TO ROS2 
ROS2 uses rclpy.logging.get_logger and level is compared with a debug severity"""