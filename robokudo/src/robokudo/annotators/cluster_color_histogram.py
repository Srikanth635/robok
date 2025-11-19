import copy
import math
from timeit import default_timer

import cv2
import numpy as np
import numpy.typing as npt
import py_trees
from matplotlib import pyplot as plt

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
import robokudo.types.scene
import robokudo.utils.cv_helper
from robokudo.cas import CASViews


class ClusterColorHistogramAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the Hue and Saturation Histogram for every Object Hypothesis (cluster) that has a RGB ROI and
    a Mask """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.histogram_cols = 16
                self.histogram_rows = 16
                self.generate_plot_output = False  # plotting takes a lot of time in matplotlib (200-500ms)

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="ClusterColorHistogramAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        color = self.get_cas().get(CASViews.COLOR_IMAGE)

        # List for visualization purposes
        self.cluster_color_info = []
        self.cluster_rois = []

        visualization_img = self.create_color_histogram_annotations(color)

        if visualization_img is None:  # no plots have been generated?
            visualization_img = copy.deepcopy(color)

        # 3D Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]

        self.get_annotator_output_struct().set_geometries(vis_geometries)
        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS

    def create_color_histogram_annotations(self, color: npt.NDArray):
        """
        Takes the image of the scene and calculates for each cluster/object hypothesis a 2D Color Histogram. The
        histogram contains the distribution of pixel values over the Hue and Saturation channel.

        :param color: The color image of the scene.
        :return: An image with a plot over all cluster histograms when
        self.descriptor.parameters.generate_plot_output is True . None otherwise.
        """
        # Iterate over everything that is a Object hypothesis and calculate the colors
        cluster_index = 0

        object_hypotheses = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)

        if self.descriptor.parameters.generate_plot_output:
            plot_columns = 3
            cluster_count = len(object_hypotheses)
            fig, axes = plt.subplots(nrows=math.ceil(cluster_count / plot_columns), ncols=plot_columns)
            fig.tight_layout()
            axes1d = axes.ravel()

        for object_hypothesis in object_hypotheses:
            if object_hypothesis.roi.mask is None:
                continue

            roi = object_hypothesis.roi.roi

            cluster_color_img = color[roi.pos.y: roi.pos.y + roi.height,
                                roi.pos.x: roi.pos.x + roi.width]

            cluster_mask = object_hypothesis.roi.mask

            color_height, color_width, color_dim = cluster_color_img.shape
            mask_height, mask_width = cluster_mask.shape

            assert (color_height == mask_height)
            assert (color_width == mask_width)

            # Convert to HSV_FULL. FULL is important, # because otherwise you just get H=0...180
            cluster_hsv_color_img = cv2.cvtColor(cluster_color_img, cv2.COLOR_BGR2HSV_FULL)

            # Generate the actual histogram
            hist_size = [self.descriptor.parameters.histogram_cols, self.descriptor.parameters.histogram_rows]
            histogram_2d = cv2.calcHist([cluster_hsv_color_img], [0, 1], cluster_mask, histSize=hist_size,
                                        ranges=[0, 256, 0, 256])
            normalized_histogram2d = histogram_2d / histogram_2d.sum()

            color_histogram_annotation = robokudo.types.annotation.ColorHistogram()
            color_histogram_annotation.normalized = True
            color_histogram_annotation.hist = normalized_histogram2d
            object_hypothesis.annotations.append(color_histogram_annotation)

            # Add the histogram to the plot if desired
            if self.descriptor.parameters.generate_plot_output:
                p = axes1d[cluster_index].imshow(normalized_histogram2d, interpolation="nearest")
                axes1d[cluster_index].set_title(f"HS(V) hist cluster={cluster_index}", fontdict={'fontsize': 8})
                axes1d[cluster_index].set_ylabel('sat')
                axes1d[cluster_index].set_xlabel('hue')

            cluster_index += 1

        # Draw the final result containing all plots if desired
        if self.descriptor.parameters.generate_plot_output:
            # https://stackoverflow.com/questions/43099734/combining-cv2-imshow-with-matplotlib-plt-show-in-real-time/43101480
            fig.canvas.draw()
            img = np.fromstring(fig.canvas.tostring_rgb(), dtype=np.uint8, sep='')
            img = img.reshape(fig.canvas.get_width_height()[::-1] + (3,))
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            plt.cla()  # cleanup figures
            return img

        return None
