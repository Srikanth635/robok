import copy
from timeit import default_timer

import cv2
import py_trees
from matplotlib import pyplot as plt

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.scene
from robokudo.cas import CASViews
import open3d as o3d


class ClusterPositionAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the 3D Position for every Object Hypothesis (cluster) that has 3d points"""

    def __init__(self, name="ClusterPositionAnnotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(ClusterPositionAnnotator, self).__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        annotations = self.get_cas().annotations
        centroids_to_visualize = []

        # Iterate over everything that is a Object hypothesis and calculate the centroid
        for annotation in annotations:
            if not isinstance(annotation, robokudo.types.scene.ObjectHypothesis):
                continue
            if annotation.points is None:
                continue

            object_hypothesis = annotation

            cluster_cloud = object_hypothesis.points
            centroid, covariance = cluster_cloud.compute_mean_and_covariance()

            position = robokudo.types.annotation.PositionAnnotation()
            position.source = type(self).__name__
            position.translation = centroid
            object_hypothesis.annotations.append(position)

            centroid_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.04)  # in meters
            centroid_sphere.paint_uniform_color([255, 0, 0])
            centroid_sphere.translate(centroid)
            centroids_to_visualize.append(centroid_sphere)

        # Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]
        vis_geometries.extend(centroids_to_visualize)

        self.get_annotator_output_struct().set_geometries(vis_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
