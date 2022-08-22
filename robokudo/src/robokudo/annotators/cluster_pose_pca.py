import copy
from timeit import default_timer

import numpy.linalg
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.scene
import robokudo.utils.transform
from robokudo.cas import CASViews
import open3d as o3d


class ClusterPosePCAAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the 3D Pose based on simple PCA for every Object Hypothesis (cluster) that has 3d points"""

    def __init__(self, name="ClusterPosePCAAnnotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(ClusterPosePCAAnnotator, self).__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        annotations = self.get_cas().annotations
        poses_to_visualize = []

        # Iterate over everything that is a Object hypothesis and calculate the centroid
        for annotation in annotations:
            if not isinstance(annotation, robokudo.types.scene.ObjectHypothesis):
                continue
            if annotation.points is None:
                continue

            object_hypothesis = annotation

            cluster_cloud = object_hypothesis.points
            centroid, covariance = cluster_cloud.compute_mean_and_covariance()
            eigenvalues, eigenvectors = numpy.linalg.eig(covariance)

            cluster_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
            t = robokudo.utils.transform.get_transform_matrix(eigenvectors, centroid)
            cluster_frame.transform(t)

            # TODO Create Pose Annotation camera/world?
            pose_annotation = robokudo.types.annotation.PoseAnnotation()
            pose_annotation.translation = list(centroid)
            pose_annotation.rotation = list(
                robokudo.utils.transform.get_quaternion_from_rotation_matrix(eigenvectors))
            pose_annotation.source = type(self).__name__
            object_hypothesis.annotations.append(pose_annotation)

            poses_to_visualize.append(cluster_frame)

        # Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]
        vis_geometries.extend(poses_to_visualize)

        self.get_annotator_output_struct().set_geometries(vis_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
