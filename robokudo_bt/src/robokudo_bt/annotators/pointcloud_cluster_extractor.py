import copy
from timeit import default_timer

import numpy
import py_trees

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
import robokudo_bt.types.annotation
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
        plane_model = self.get_cas().get(CASViews.PLANE)
        if plane_model is None:
            self.feedback_message = "No plane model. Fail."
            return py_trees.Status.FAILURE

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

        # Visualization
        self.get_annotator_output_struct().set_cloud(on_plane_cloud)



        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
