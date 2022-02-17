import copy
from timeit import default_timer

import numpy
import numpy as np
import py_trees
from matplotlib import pyplot as plt

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
import robokudo_bt.types.annotation
import robokudo_bt.types.scene
import robokudo_bt.utils.o3d_helper
from robokudo_bt.cas import CASViews
from queue import Queue

import open3d as o3d


class PointCloudClusterExtractor(robokudo_bt.annotators.core.ThreadedAnnotator):
    def __init__(self, name="PointCloudClusterExtractor", ):
        super(PointCloudClusterExtractor, self).__init__(name)

    def compute(self, success: Queue, feedback_message: Queue):
        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        print(f"Loaded cloud with {len(cloud.points)} points")
        # plane_model = self.get_cas().get(CASViews.PLANE)
        plane_model = self.get_cas().filter_annotations_by_type(robokudo_bt.types.annotation.Plane)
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

        # Construct OBB which is used to segment objects on the plane
        # We need to transform it so that it is on top of the found plane
        above_plane_obb = o3d.geometry.OrientedBoundingBox()
        above_plane_obb.extent = numpy.array([plane_obb.extent[0], plane_obb.extent[1], 0.8])

        on_plane_obb = robokudo_bt.utils.o3d_helper.put_obb_on_target_obb(above_plane_obb, plane_obb)
        on_plane_cloud = outlier_cloud.crop(on_plane_obb)
        on_plane_cloud_indices = on_plane_obb.get_point_indices_within_bounding_box(outlier_cloud.points)
        assert (isinstance(on_plane_cloud, o3d.geometry.PointCloud))
        labels = numpy.array(on_plane_cloud.cluster_dbscan(eps=0.03, min_points=90, print_progress=True))

        max_label = labels.max()
        self.logger.debug(f"point cloud has {max_label + 1} clusters")
        clusters = {}

        cmap = plt.get_cmap("tab20")
        all_vis_clouds = []

        visualization_cloud = o3d.geometry.PointCloud()
        # DBScan returns label==-1 for all points that appear to be noise
        for val in range(labels.min(), labels.max() + 1):
            # Work the indices back from our crop towards our original pointcloud
            # This will allow us to reference the full Cloud in the CAS
            # directly and we don't need to store partial pointclouds
            cluster_indices = numpy.where(labels == val)[0]
            cluster_indices_in_outlier_cloud = numpy.take(on_plane_cloud_indices, cluster_indices)
            cluster_cloud = outlier_cloud.select_by_index(list(cluster_indices_in_outlier_cloud))

            clusters[val] = {
                'cloud': cluster_cloud,
                'vis_cloud': copy.deepcopy(cluster_cloud)
            }

            clusters[val]['vis_cloud'].paint_uniform_color(cmap.colors[val + 1])  # +1 to get around-1 for noise.
            all_vis_clouds.append(clusters[val]['vis_cloud'])

            self.logger.debug(f"Extracted cluster {val} with {len(cluster_cloud.points)} points")

            # Add each cluster to CAS
            object_hypothesis = robokudo_bt.types.scene.ObjectHypothesis()
            object_hypothesis.source = self.name
            object_hypothesis.points = cluster_cloud
            object_hypothesis.point_indices = [cluster_indices_in_outlier_cloud]
            self.get_cas().annotations.append(object_hypothesis)

        # TODO Make this(PC concatenation with color) a helper function in utils.o3d_helper
        all_points = np.concatenate([c.points for c in all_vis_clouds])
        all_colors = np.concatenate([c.colors for c in all_vis_clouds])
        visualization_cloud.points = o3d.utility.Vector3dVector(all_points)
        visualization_cloud.colors = o3d.utility.Vector3dVector(all_colors)

        # Visualization
        self.get_annotator_output_struct().set_cloud(visualization_cloud)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
