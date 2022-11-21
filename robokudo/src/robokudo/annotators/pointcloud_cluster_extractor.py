import copy
from timeit import default_timer

import cv2
import numpy
import numpy as np
import py_trees
from matplotlib import pyplot as plt

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
import robokudo.types.scene
import robokudo.types.cv
import robokudo.utils.o3d_helper
import robokudo.utils.transform
from robokudo.cas import CASViews
from queue import Queue
from scipy.spatial.transform import Rotation as R
import open3d as o3d


class PointCloudClusterExtractor(robokudo.annotators.core.ThreadedAnnotator):
    """
    Annotator for object detection.
    The main idea is to look for the Plane annotation in the CAS extract the points that belong to  he plane,
    constructs an oriented bounding box around it, pull it up to create volume above the plane and
    then extract all the inlier points. After that, a clustering process is executed
    and each cluster is annotated in the CAS.
    """

    DILATION_KERNEL = np.ones((3, 3), np.uint8)

    def __init__(self, name="PointCloudClusterExtractor", ):
        super(PointCloudClusterExtractor, self).__init__(name)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def compute(self, success: Queue, feedback_message: Queue):
        self.rk_logger.error(f"1 PCE Thread exception is {robokudo.utils.error_handling.get_blackboard_exception()}")
        q = self.get_cas().get(CASViews.QUERY)
        self.rk_logger.error(f"2 PCE Thread exception is {robokudo.utils.error_handling.get_blackboard_exception()}")
        if q.type == 'fail':
            raise Exception("Some Foobar happened")

        dbscan_min_cluster_count = 90  # TODO why this is sensitive. Make it a proper descriptor
        min_cluster_count = 1000  # TODO make this a proper descriptor
        min_on_plane_point_count = 90  # TODO make this a proper descriptor

        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        color2depth_ratio = self.get_cas().get(CASViews.COLOR2DEPTH_RATIO)
        pc_cam_intrinsics = self.get_cas().get(CASViews.PC_CAM_INTRINSIC)
        assert (isinstance(pc_cam_intrinsics, o3d.camera.PinholeCameraIntrinsic))

        color = self.get_cas().get(CASViews.COLOR_IMAGE)
        height, width, d = color.shape
        mask = numpy.zeros((height, width), numpy.uint8)

        # print(f"Loaded cloud with {len(cloud.points)} points")
        # plane_model = self.get_cas().get(CASViews.PLANE)
        plane_model = self.get_cas().filter_annotations_by_type(robokudo.types.annotation.Plane)
        if plane_model is None or plane_model == []:
            self.feedback_message = "No plane model. Fail."
            return py_trees.Status.FAILURE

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
        if on_plane_point_count < min_on_plane_point_count:
            self.rk_logger.debug(
                f"above plane point cloud has not enough points ({on_plane_point_count} < {min_on_plane_point_count}). Skipping")
            return py_trees.Status.FAILURE

        labels = numpy.array(
            on_plane_cloud.cluster_dbscan(eps=0.03, min_points=dbscan_min_cluster_count, print_progress=True))

        max_label = labels.max()
        self.rk_logger.debug(f"point cloud has {max_label + 1} clusters")

        clusters = {}

        cmap = plt.get_cmap("tab20")

        visualization_cloud = o3d.geometry.PointCloud()

        all_vis_clouds = []
        # All x/y coordinates from the projected clusters to the 2d image
        all_x = []
        all_y = []

        object_hypotheses = []
        # DBScan returns label==-1 for all points that appear to be noise
        for val in range(0, labels.max() + 1):
            cluster_indices = numpy.where(labels == val)[0]
            # TODO bring this back in without making the visualization explode
            if len(cluster_indices) < min_cluster_count:
                self.rk_logger.debug(f"Skipping cluster {val} with {len(cluster_indices)} points")
                continue

            # Work the indices back from our crop towards our original pointcloud
            # This will allow us to reference the full Cloud in the CAS
            # directly and we don't need to store partial pointclouds
            cluster_indices_in_outlier_cloud = numpy.take(on_plane_cloud_indices, cluster_indices)
            cluster_cloud = outlier_cloud.select_by_index(list(cluster_indices_in_outlier_cloud))

            clusters[val] = {
                'cloud': cluster_cloud,
                'vis_cloud': copy.deepcopy(cluster_cloud)
            }

            clusters[val]['vis_cloud'].paint_uniform_color(cmap.colors[val + 1])  # +1 to get around-1 for noise.
            all_vis_clouds.append(clusters[val]['vis_cloud'])

            self.rk_logger.debug(f"Extracted cluster {val} with {len(cluster_cloud.points)} points")

            # Add each cluster to CAS
            object_hypothesis = robokudo.types.scene.ObjectHypothesis()
            object_hypothesis.source = self.name
            object_hypothesis.points = cluster_cloud
            object_hypothesis.point_indices = [cluster_indices_in_outlier_cloud]

            # Project 3D points to image plane for ROI generation
            # K = numpy.asarray(o3d.camera.PinholeCameraIntrinsic(
            #     o3d.camera.PinholeCameraIntrinsicParameters.PrimeSenseDefault).intrinsic_matrix)
            K = pc_cam_intrinsics.intrinsic_matrix
            cropped_3d_points = numpy.asarray(cluster_cloud.points)
            uvd = cropped_3d_points @ K.T
            x = (uvd[:, 0] / uvd[:, 2]).astype(int)
            y = (uvd[:, 1] / uvd[:, 2]).astype(int)

            # We have to respect the ratio of the depth and rgb image to properly project back.
            # Invert from RGB-> Depth to Depth->RGB
            depth2color_ratio = (1 / color2depth_ratio[0], 1 / color2depth_ratio[1])
            x_scaled = (x * depth2color_ratio[0]).astype(int)
            y_scaled = (y * depth2color_ratio[1]).astype(int)

            mask[y_scaled, x_scaled] = 255
            # all_x.extend(x_scaled)
            # all_y.extend(y_scaled)

            # height, width, d = self.color.shape
            # print(f"  ROI is between {x_scaled.min()}x{y_scaled.min()} and {x_scaled.max()}x{y_scaled.max()}")
            object_hypothesis.id = val
            object_hypothesis.roi.roi.pos.x = x_scaled.min()
            object_hypothesis.roi.roi.pos.y = y_scaled.min()
            object_hypothesis.roi.roi.width = x_scaled.max() - x_scaled.min()
            object_hypothesis.roi.roi.height = y_scaled.max() - y_scaled.min()

            roi = object_hypothesis.roi.roi

            object_hypothesis.roi.mask = mask[roi.pos.y: roi.pos.y + roi.height,
                                              roi.pos.x: roi.pos.x + roi.width]
            object_hypothesis.roi.mask = cv2.dilate(object_hypothesis.roi.mask, self.DILATION_KERNEL, iterations=1)

            self.get_cas().annotations.append(object_hypothesis)
            object_hypotheses.append(object_hypothesis)

        if len(object_hypotheses) == 0:
            self.rk_logger.warning(f"No Clusters have been found.")
            end_timer = default_timer()
            self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
            return py_trees.Status.FAILURE

        ##### Visualization
        # 3D

        # TODO Make this(PC concatenation with color) a helper function in utils.o3d_helper
        all_points = np.concatenate([c.points for c in all_vis_clouds])
        all_colors = np.concatenate([c.colors for c in all_vis_clouds])
        visualization_cloud.points = o3d.utility.Vector3dVector(all_points)
        visualization_cloud.colors = o3d.utility.Vector3dVector(all_colors)

        plane_normal = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        t = robokudo.utils.transform.get_transform_matrix(plane_obb.R, plane_obb.center)
        plane_normal.transform(t)
        # print(f"Plane OBB rotation: {plane_obb.R}")

        x = [
            {"name": "Visualization cloud PCE", "geometry": visualization_cloud},
            {"name": "Plane OBB", "geometry": plane_obb},
            {"name": "Plane Normal", "geometry": plane_normal},
            {"name": "On Plane OBB", "geometry": on_plane_obb},
        ]

        self.get_annotator_output_struct().set_geometries(x)

        # mask[all_y, all_x] = (255, 255, 255)
        mask = cv2.dilate(mask, self.DILATION_KERNEL, iterations=1)
        # make mask a 3 channel mask in order to make it work with addWeighted
        mask3d = np.stack((mask,mask,mask), axis=2)

        visualization_img = cv2.addWeighted(color, 0.5, mask3d, 0.5, 0)

        for oh in object_hypotheses:
            assert (isinstance(oh, robokudo.types.scene.ObjectHypothesis))
            oh_roi = oh.roi.roi
            upper_left = (oh_roi.pos.x, oh_roi.pos.y)
            upper_left_text = (oh_roi.pos.x, oh_roi.pos.y - 5)

            font = cv2.FONT_HERSHEY_COMPLEX
            visualization_img = cv2.putText(visualization_img, f"ROI-{oh.id}({len(oh.points.points)})",
                                            upper_left_text, font, 0.5, (0, 0, 255), 1, 2)
            visualization_img = cv2.rectangle(visualization_img,
                                              upper_left,
                                              (oh_roi.pos.x + oh_roi.width, oh_roi.pos.y + oh_roi.height),
                                              (0, 0, 255), 2)

        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
