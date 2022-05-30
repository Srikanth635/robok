import copy
from enum import Enum
from timeit import default_timer

import cv2
import numpy as np
import numpy.ma
import numpy.typing as npt

import numba
import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
import robokudo.types.scene
import robokudo.utils.cv_helper
from robokudo.cas import CASViews


class BlurAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the 'blur' metric"""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.blur_threshold = 100
                self.return_failure_above_threshold = True  # Let this behaviour return failure to stop the
                # advancement of the current pipeline

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="BlurAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(BlurAnnotator, self).__init__(name, descriptor)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)

    def compute_bluriness(self, img):
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        return cv2.Laplacian(img, cv2.CV_64F).var()

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        color = self.get_cas().get(CASViews.COLOR_IMAGE)

        bluriness = self.compute_bluriness(color)

        visualization_img = copy.deepcopy(color)
        font = cv2.FONT_HERSHEY_COMPLEX
        visualization_img = cv2.putText(visualization_img, f"Bluriness: {bluriness}",
                                        (20, 90), font, 1, (0, 0, 255), 1, 2)

        # 3D Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]

        self.get_annotator_output_struct().set_geometries(vis_geometries)
        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
