import copy
from timeit import default_timer

import open3d as o3d
import py_trees

import robokudo.utils.annotator_helper
import robokudo.utils.error_handling
from robokudo.cas import CASViews


class PointcloudCheckAnnotator(robokudo.annotators.core.BaseAnnotator):
    """
    Check if the CASViews.Cloud contains more than X points.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                # Return FAILURE if CASViews.CLOUD has less than this amount of points
                self.point_threshold = 100

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PointcloudcloudCheckAnnotator", descriptor=Descriptor()):
        super().__init__(name, descriptor)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        assert (isinstance(cloud, o3d.geometry.PointCloud))
        point_count = len(cloud.points)
        if point_count < self.descriptor.parameters.point_threshold:
            raise Exception(f"Scene Pointcloud size({point_count}) is below "
                            f"threshold of {self.descriptor.parameters.point_threshold}")

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
