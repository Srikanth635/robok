import copy
from timeit import default_timer

import cv2
import numpy as np
import py_trees
import rospy
import numpy

import open3d as o3d

import robokudo
import robokudo.annotators.core
import robokudo.utils.error_handling
from robokudo.cas import CASViews

from ddynamic_reconfigure_python.ddynamic_reconfigure import DDynamicReconfigure


def on_trackbar(x):
    pass


class StaticObjectDetectorAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Find a cluster based on a preconfigured Bounding Box and Class name."""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.bounding_box_x = 1
                self.bounding_box_y = 1
                self.bounding_box_width = 10
                self.bounding_box_height = 10
                self.class_name = "unknown"

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def dyn_rec_callback(self, config, level):
        rospy.loginfo("Received reconf call: " + str(config))
        self.descriptor.parameters.bounding_box_x = config['bounding_box_x']
        self.descriptor.parameters.bounding_box_y = config['bounding_box_y']
        self.descriptor.parameters.bounding_box_width = config['bounding_box_width']
        self.descriptor.parameters.bounding_box_height = config['bounding_box_height']
        self.descriptor.parameters.class_name = config['class_name']
        return config

    def __init__(self, name="StaticObjectDetector", descriptor=Descriptor()):
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

        self.ddynrec = DDynamicReconfigure("StaticObjectDetector")

        # Add variables (name, description, default value, min, max, edit_method)
        self.ddynrec.add_variable("bounding_box_x", "Bounding Box X", self.descriptor.parameters.bounding_box_x, 0,
                                  3000)
        self.ddynrec.add_variable("bounding_box_y", "Bounding Box Y", self.descriptor.parameters.bounding_box_y, 0,
                                  3000)
        self.ddynrec.add_variable("bounding_box_width", "Bounding Box Width",
                                  self.descriptor.parameters.bounding_box_width, 0, 3000)
        self.ddynrec.add_variable("bounding_box_height", "Bounding Box Height",
                                  self.descriptor.parameters.bounding_box_height, 0, 3000)
        self.ddynrec.add_variable("class_name", "Classname of detected object",
                                  self.descriptor.parameters.class_name, "unknown")

        self.ddynrec.start(self.dyn_rec_callback)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        start_timer = default_timer()

        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        self.depth = self.get_cas().get(CASViews.DEPTH_IMAGE)
        self.cam_intrinsics = copy.deepcopy(self.get_cas().get(CASViews.CAM_INTRINSIC))

        # Scale the image down so that it matches the depth image size
        resized_color = None
        try:
            resized_color = robokudo.utils.cv_helper.get_scaled_color_image_for_depth_image(self.get_cas(), self.color)
            robokudo.utils.annotator_helper.scale_cam_intrinsics(self)
        except RuntimeError as e:
            self.rk_logger.error(
                "No color to depth ratio set by your camera driver! Can't scale image for Point Cloud creation.")
            raise Exception(
                "No color to depth ratio set by your camera driver! Can't scale image for Point Cloud creation.")


        # Cluster creation
        # Here we'll exploit, that the depth creation in open3d will ignore depth values of 0
        # https://github.com/isl-org/Open3D/issues/1662
        # color_rgb = cv2.cvtColor(self.color, cv2.COLOR_BGR2RGB)
        color_rgb = cv2.cvtColor(resized_color, cv2.COLOR_BGR2RGB)
        # depth_masked = copy.deepcopy(self.depth)
        mask = np.zeros_like(self.depth, dtype=np.uint8)

        x1 = self.descriptor.parameters.bounding_box_x
        x2 = self.descriptor.parameters.bounding_box_x + self.descriptor.parameters.bounding_box_width
        y1 = self.descriptor.parameters.bounding_box_y
        y2 = self.descriptor.parameters.bounding_box_y + self.descriptor.parameters.bounding_box_height

        mask[int(y1): int(y2), int(x1): int(x2)] = 1
        depth_masked = numpy.where(mask == 1, mask, 0)  # mask all depth values

        o3d_color = o3d.geometry.Image(color_rgb)
        o3d_depth = o3d.geometry.Image(depth_masked)  # Please note that depth values should be in mm
        rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d_color, o3d_depth,
                                                                        convert_rgb_to_intensity=False,
                                                                        depth_trunc=9.0)

        cloud = o3d.geometry.PointCloud.create_from_rgbd_image(
            rgbd_image,
            self.cam_intrinsics)

        self.get_annotator_output_struct().set_geometries(cloud)

        object_hypotheses = []

        # Create object hypothesis
        # Add each cluster to CAS
        object_hypothesis = robokudo.types.scene.ObjectHypothesis()
        object_hypothesis.id = 0
        object_hypothesis.source = self.name
        object_hypothesis.points = cloud
        object_hypothesis.point_indices = None  # TODO?

        object_hypothesis.roi.roi.pos.x = self.descriptor.parameters.bounding_box_x
        object_hypothesis.roi.roi.pos.y = self.descriptor.parameters.bounding_box_y
        object_hypothesis.roi.roi.width = self.descriptor.parameters.bounding_box_width
        object_hypothesis.roi.roi.height = self.descriptor.parameters.bounding_box_height

        classification_annotation = robokudo.types.annotation.Classification()
        classification_annotation.classname = self.descriptor.parameters.class_name
        classification_annotation.source = 'StaticObjectDetectorAnnotator'
        classification_annotation.confidence = 1.0
        object_hypothesis.annotations.append(classification_annotation)

        object_hypotheses.append(object_hypothesis)
        self.get_cas().annotations.append(object_hypothesis)

        #
        # Create visualization Output
        #
        visualization_img = copy.deepcopy(self.color)

        for oh in object_hypotheses:
            assert (isinstance(oh, robokudo.types.scene.ObjectHypothesis))
            oh_roi = oh.roi.roi
            upper_left = (oh_roi.pos.x, oh_roi.pos.y)
            upper_left_text = (oh_roi.pos.x, oh_roi.pos.y - 5)

            font = cv2.FONT_HERSHEY_COMPLEX
            visualization_img = cv2.putText(visualization_img, f"ROI-{oh.id}({len(oh.points.points)})",
                                            upper_left_text, font, 0.5, (0, 0, 255), 1, 2)
            visualization_img = cv2.rectangle(visualization_img,
                                              upper_left,
                                              (oh_roi.pos.x + oh_roi.width, oh_roi.pos.y + oh_roi.height),
                                              (0, 0, 255), 2)

        self.get_annotator_output_struct().set_image(visualization_img)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS

