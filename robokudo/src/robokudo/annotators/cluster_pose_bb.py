import copy
import math
from timeit import default_timer

import cv2
import numpy.linalg
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.scene
import robokudo.utils.transform
from robokudo.cas import CASViews
import open3d as o3d


class ClusterPoseBBAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the 3D Position for every Object Hypothesis (cluster) that has 3d points.
    The pose will be calculated by building an z-axis aligned Oriented Bounding Box for every cluster.
    BB rotation is determined by projecting the cluster 3d points to the world transform and then calculate
    a minimum area BB in 2d."""

    def __init__(self, name="ClusterPoseBBAnnotator"):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        annotations = self.get_cas().annotations
        geometries_to_visualize = []

        # Iterate over everything that is a Object hypothesis and calculate the centroid
        for annotation in annotations:
            if not isinstance(annotation, robokudo.types.scene.ObjectHypothesis):
                continue
            if annotation.points is None or len(annotation.points.points) <= 10:
                continue

            object_hypothesis = annotation

            # Since we need to do some transformations on the data, we'll deepcopy them first to
            # avoid altering the points in the CAS
            cluster_cloud = copy.deepcopy(object_hypothesis.points)

            try:
                cluster_cloud_in_world = robokudo.utils.annotator_helper.transform_cloud_from_cam_to_world(
                    self.get_cas(), cluster_cloud, transform_inplace=True)
            except Exception as e:
                self.rk_logger.warning(f"Couldn't find camera viewpoint in the CAS."
                                       f"Fail. Error: {e}")
                return py_trees.Status.FAILURE

            # Project cluster points to 2d (onto the world plane with z as the normal)

            min_x, min_y, min_z = numpy.asarray(cluster_cloud_in_world.points).min(axis=0)
            max_x, max_y, max_z = numpy.asarray(cluster_cloud_in_world.points).max(axis=0)

            # Calculate 2d point set by ignoring z-axis for every row in the cluster points
            # Multiply by 1000 to create image coordinates from meters
            cluster_cloud_mat_2d = (numpy.asarray(cluster_cloud_in_world.points)[:, 0:2] * 1000).astype(numpy.int32)
            (rect_center2d, rect_size, rect_angle) = cv2.minAreaRect(cluster_cloud_mat_2d)

            # rect size idx 0 = width
            if rect_size[0] < rect_size[1]:
                rect_angle += 90
                new_rect_size = (rect_size[1], rect_size[0])
                rect_size = new_rect_size

            bb_size = numpy.asarray(rect_size) / 1000.0

            translation_in_world = (max_x + min_x) / 2, (max_y + min_y) / 2, (max_z + min_z) / 2

            sinA = math.sin(rect_angle / 180.0 * math.pi)
            cosA = math.cos(rect_angle / 180.0 * math.pi)

            # Rotation around z (up-axis in world coordinates)
            rotation_matrix_in_world = [[cosA, -sinA, 0],
                                        [sinA, cosA, 0],
                                        [0, 0, 1]]

            # We've now got the cluster translation and rotation in world coordinates.
            # Transform back to sensor coordinates
            cluster_transform_in_world = robokudo.utils.transform.get_transform_matrix(rotation_matrix_in_world,
                                                                                       translation_in_world)

            cam_to_world_stamped_transform = self.get_cas().get(CASViews.VIEWPOINT_CAM_TO_WORLD)
            assert (isinstance(cam_to_world_stamped_transform, robokudo.types.tf.StampedTransform))

            cam_to_world_transform = robokudo.utils.transform.get_transform_matrix_from_q(
                cam_to_world_stamped_transform.rotation,
                cam_to_world_stamped_transform.translation)
            cam_to_world_transform_inv = numpy.linalg.inv(cam_to_world_transform)

            cluster_transform_in_cam = numpy.matmul(cam_to_world_transform_inv, cluster_transform_in_world)

            # Draw a frame in the visualization
            cluster_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
            cluster_frame.transform(cluster_transform_in_cam)
            geometries_to_visualize.append(cluster_frame)

            # Annotate the pose information
            pose_annotation = robokudo.types.annotation.PoseAnnotation()
            cluster_translation_in_cam = cluster_transform_in_cam[:3, 3]
            cluster_rotation_in_cam = cluster_transform_in_cam[:3, :3]
            pose_annotation.translation = list(cluster_translation_in_cam)
            pose_annotation.rotation = list(
                robokudo.utils.transform.get_quaternion_from_rotation_matrix(cluster_rotation_in_cam))
            pose_annotation.source = type(self).__name__
            object_hypothesis.annotations.append(pose_annotation)

            # Generate a BB from the cluster info
            cluster_obb = o3d.geometry.OrientedBoundingBox(center=cluster_translation_in_cam,
                                                           R=cluster_rotation_in_cam,
                                                           extent=numpy.array([bb_size[0], bb_size[1], max_z - min_z]))

            rk_bb = robokudo.types.annotation.BoundingBox3DAnnotation()
            rk_bb.x_length = bb_size[0]
            rk_bb.y_length = bb_size[1]
            rk_bb.z_length = max_z - min_z
            rk_bb.pose.translation = cluster_translation_in_cam
            rk_bb.pose.rotation = pose_annotation.rotation
            rk_bb.source = type(self).__name__

            object_hypothesis.annotations.append(rk_bb)

            geometries_to_visualize.append(cluster_obb)

        # Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]
        vis_geometries.extend(geometries_to_visualize)

        self.get_annotator_output_struct().set_geometries(vis_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
