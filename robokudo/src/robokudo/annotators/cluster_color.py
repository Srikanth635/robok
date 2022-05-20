import copy
from enum import Enum
from timeit import default_timer

import cv2
import numpy.ma
import py_trees
from matplotlib import pyplot as plt

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.scene
from robokudo.cas import CASViews

from line_profiler_pycharm import profile


class ClusterColorAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Calculate the semantic color and color histogram for every Object Hypothesis (cluster) that has a RGB ROI and
    a Mask """

    # Parameters
    # TODO: Make this proper descriptor/parameters in RK!

    NUM_OF_COLORS = 6
    COLOR_RANGE = 256 / NUM_OF_COLORS

    MIN_VALUE_COLOR_ = 60
    MIN_SATURATION_COLOR_ = 60
    MAX_VALUE_BLACK_ = 60
    MIN_VALUE_WHITE_ = 120
    HISTOGRAM_COLS_ = 16
    HISTOGRAM_ROWS_ = 16

    class Color(Enum):
        RED = 0,
        YELLOW = 1,
        GREEN = 2,
        CYAN = 3,
        BLUE = 4,
        MAGENTA = 5,
        WHITE = 6,
        BLACK = 7,
        GREY = 8,
        # COUNT # Use len(Color) instead

    # Use Color.RED.name for string. Maybe append a .lower() if you need it lowercase.
    # color_names = {
    #     Color.RED : 'red',
    # }

    color_rgb_values = {
        Color.RED: (255, 0, 0),
        Color.YELLOW: (255, 255, 0),
        Color.GREEN: (0, 255, 0),
        Color.CYAN: (0, 255, 255),
        Color.BLUE: (0, 0, 255),
        Color.MAGENTA: (255, 0, 255),
        Color.WHITE: (255, 255, 255),
        Color.BLACK: (0, 0, 0),
        Color.GREY: (127, 127, 127),
    }

    def __init__(self, name="ClusterColorAnnotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(ClusterColorAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)

        # This list defines the range of a certain color.
        hue_intervals = [i * self.COLOR_RANGE + self.COLOR_RANGE / 2 + 0.5 for i in
                         range(0, self.NUM_OF_COLORS)]

        self.color_hue_positions = {
            self.Color.RED: hue_intervals[0],
            self.Color.YELLOW: hue_intervals[1],
            self.Color.GREEN: hue_intervals[2],
            self.Color.CYAN: hue_intervals[3],
            self.Color.BLUE: hue_intervals[4],
            self.Color.MAGENTA: hue_intervals[5],
        }

    @profile
    def count_colors(self, hsv_image, mask):
        all_image_pixel_values_in_mask = hsv_image[mask == 255]
        color_count = {
            self.Color.RED: 0,
            self.Color.YELLOW: 0,
            self.Color.GREEN: 0,
            self.Color.CYAN: 0,
            self.Color.BLUE: 0,
            self.Color.MAGENTA: 0,
            self.Color.WHITE: 0,
            self.Color.BLACK: 0,
            self.Color.GREY: 0,
        }

        # indices
        # hue = 0
        # sat = 1
        # val = 2

        # https://stackoverflow.com/questions/7662458/how-to-split-an-array-according-to-a-condition-in-numpy
        def split(arr, cond):
            return [arr[cond], arr[~cond]]

        # Input matrix
        im = all_image_pixel_values_in_mask
        # We'll now create multiple pixel lists (pl) in a divide and conquer fashion.
        # Effectively reducing the number of pixels we have to analyze
        # TODO could this be faster with Cython?
        pl_color, pl_bw_range = split(im, numpy.logical_and(im[:, 1] > self.MIN_SATURATION_COLOR_,
                                                                            im[:, 2] > self.MIN_VALUE_COLOR_))

        pl_black, pl_grey_white = split(pl_bw_range, pl_bw_range[:, 2] <= self.MAX_VALUE_BLACK_)
        pl_white, pl_grey = split(pl_grey_white, pl_grey_white[:, 2] > self.MIN_VALUE_WHITE_)

        # Check on the HUE channel the color and reduce the list of pixels piece-by-piece
        pl_red, pl_rest = split(pl_color, pl_color[:, 0] < self.color_hue_positions[self.Color.RED])
        pl_yellow, pl_rest = split(pl_rest, pl_rest[:, 0] < self.color_hue_positions[self.Color.YELLOW])
        pl_green, pl_rest = split(pl_rest, pl_rest[:, 0] < self.color_hue_positions[self.Color.GREEN])
        pl_cyan, pl_rest = split(pl_rest, pl_rest[:, 0] < self.color_hue_positions[self.Color.CYAN])
        pl_blue, pl_rest = split(pl_rest, pl_rest[:, 0] < self.color_hue_positions[self.Color.BLUE])
        pl_magenta, pl_rest = split(pl_rest, pl_rest[:, 0] < self.color_hue_positions[self.Color.MAGENTA])


        # result = im[numpy.logical_and(im[:,1] > self.MIN_SATURATION_COLOR_, im[:,2] > self.MIN_VALUE_COLOR_)]
        # split_arr = split(im, im[:,1] > self.MIN_SATURATION_COLOR_ & im[:,2] > self.MIN_VALUE_COLOR_)

        # for pixel in all_image_pixel_values_in_mask:
        #     hue, sat, val = pixel
        #     if sat > self.MIN_SATURATION_COLOR_ and val > self.MIN_VALUE_COLOR_:
        #         if hue < self.color_hue_positions[self.Color.RED]:
        #             color_count[self.Color.RED] += 1
        #         elif hue < self.color_hue_positions[self.Color.YELLOW]:
        #             color_count[self.Color.YELLOW] += 1
        #         elif hue < self.color_hue_positions[self.Color.GREEN]:
        #             color_count[self.Color.GREEN] += 1
        #         elif hue < self.color_hue_positions[self.Color.CYAN]:
        #             color_count[self.Color.CYAN] += 1
        #         elif hue < self.color_hue_positions[self.Color.BLUE]:
        #             color_count[self.Color.BLUE] += 1
        #         elif hue < self.color_hue_positions[self.Color.MAGENTA]:
        #             color_count[self.Color.MAGENTA] += 1
        #     elif val <= self.MAX_VALUE_BLACK_:
        #         color_count[self.Color.BLACK] += 1
        #     elif val > self.MIN_VALUE_WHITE_:
        #         color_count[self.Color.WHITE] += 1
        #     else:
        #         color_count[self.Color.GREY] += 1

        return len(all_image_pixel_values_in_mask)

    def update(self):
        start_timer = default_timer()

        cloud = self.get_cas().get(CASViews.CLOUD)
        color = self.get_cas().get(CASViews.COLOR_IMAGE)
        annotations = self.get_cas().annotations

        # Iterate over everything that is a Object hypothesis and calculate the centroid
        for annotation in annotations:
            if not isinstance(annotation, robokudo.types.scene.ObjectHypothesis):
                continue
            if annotation.roi.mask is None:
                continue

            object_hypothesis = annotation
            roi = object_hypothesis.roi.roi

            cluster_color_img = color[roi.pos.y: roi.pos.y + roi.height,
                                roi.pos.x: roi.pos.x + roi.width]

            cluster_mask = object_hypothesis.roi.mask

            color_height, color_width, color_dim = cluster_color_img.shape
            mask_height, mask_width = cluster_mask.shape

            assert (color_height == mask_height)
            assert (color_width == mask_width)

            cluster_hsv_color_img = cv2.cvtColor(cluster_color_img, cv2.COLOR_BGR2HSV)

            self.count_colors(cluster_hsv_color_img, cluster_mask)

            # cv2.imshow("ClusterColor", cluster_color_img)
            # cv2.imshow("ClusterColor", masked_color_img)

            continue

        # Visualization
        vis_geometries = [
            {"name": "Cloud", "geometry": cloud},
        ]

        self.get_annotator_output_struct().set_geometries(vis_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
