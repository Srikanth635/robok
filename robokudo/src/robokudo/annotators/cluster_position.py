import copy
from timeit import default_timer
from typing import List

import open3d as o3d
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
import robokudo.types.scene
from robokudo.cas import CASViews


class ClusterPositionAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the 3D Position for every Object Hypothesis (cluster) or Annotation that has 3d points"""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                # On which data shall we perform the position estimation?
                # Object Hypothesis or specific annotations like CloudAnnotation?
                self.analysis_scope = robokudo.types.scene.ObjectHypothesis
                self.visualizer_point_radius = 0.04  # in meters

    def __init__(self, name="ClusterPositionAnnotator", descriptor=Descriptor()):
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        centroids_to_visualize = []

        object_hypotheses = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)

        for object_hypothesis in object_hypotheses:
            if object_hypothesis.points is None:
                continue

            if self.descriptor.parameters.analysis_scope == robokudo.types.annotation.CloudAnnotation:
                o_clouds: List[robokudo.types.annotation.CloudAnnotation] = robokudo.cas.CAS.filter_by_type(
                    robokudo.types.annotation.CloudAnnotation, object_hypothesis.annotations)
                if len(o_clouds) == 0:
                    self.rk_logger.warning("CloudAnnotation mode, but no CloudAnnotation found on object")
                    continue

                cluster_cloud = o_clouds[0].points
            else:
                cluster_cloud = object_hypothesis.points
            centroid, covariance = cluster_cloud.compute_mean_and_covariance()

            position = self.position_annotation_from_centroid(centroid)
            object_hypothesis.annotations.append(position)

            self.add_centroid_to_vis(centroid, centroids_to_visualize)

        # Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]
        vis_geometries.extend(centroids_to_visualize)

        self.get_annotator_output_struct().set_geometries(vis_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS

    def position_annotation_from_centroid(self, centroid):
        position = robokudo.types.annotation.PositionAnnotation()
        position.source = type(self).__name__
        position.translation = centroid
        return position

    def add_centroid_to_vis(self, centroid, centroids_to_visualize):
        centroid_sphere = o3d.geometry.TriangleMesh.create_sphere(
            radius=self.descriptor.parameters.visualizer_point_radius)  # in meters
        centroid_sphere.paint_uniform_color([255, 0, 0])
        centroid_sphere.translate(centroid)
        centroids_to_visualize.append(centroid_sphere)
