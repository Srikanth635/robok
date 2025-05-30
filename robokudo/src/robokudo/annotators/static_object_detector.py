"""
Robokudo Static Object Detector Module

This module provides functionality for detecting objects at predefined locations
using either manually configured bounding boxes or object knowledge from a database.
The detector can create object hypotheses with poses, masks, and class labels.

.. note::
   All poses are defined relative to the camera frame by default unless pose_in_world_coordinates is True.
"""
import copy
from timeit import default_timer

import cv2
import numpy
import numpy as np
import py_trees
import rospy
from ddynamic_reconfigure_python.ddynamic_reconfigure import DDynamicReconfigure

import robokudo
import robokudo.annotators.core
import robokudo.types.annotation
import robokudo.types.scene
import robokudo.utils.cv_helper
import robokudo.utils.error_handling
import robokudo.utils.knowledge
import robokudo.utils.o3d_helper
import robokudo.utils.type_conversion
from robokudo.cas import CASViews
from robokudo.utils.transform import get_rotation_matrix_from_euler_angles


def on_trackbar(x):
    """Callback function for trackbar changes.
    
    :param x: New trackbar value
    :type x: int
    """
    pass


class StaticObjectDetectorAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Find a cluster based on a preconfigured Bounding Box, Pose and Class name.
    
    This annotator can:
    
    * Create object hypotheses at fixed locations using manual bounding box coordinates
    * Load object knowledge from a database to automatically infer bounding boxes
    * Generate pose annotations in either camera or world coordinates
    * Create masks for the detected regions
    
    .. note::
       The detector supports both Euler angles and quaternions for rotation specification.
       Parameters can be dynamically reconfigured through ROS dynamic reconfigure.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        """Configuration descriptor for the StaticObjectDetectorAnnotator.
        
        Defines all configurable parameters including:
        
        * Bounding box dimensions and position
        * Object knowledge database settings
        * Pose generation options
        * Coordinate frame settings
        """
        
        class Parameters:
            """Parameters controlling the static object detection behavior."""
            def __init__(self):
                self.bounding_box_x = 1
                self.bounding_box_y = 1
                self.bounding_box_width = 10
                self.bounding_box_height = 10

                # If setting this to True, we detect a certain object stored in the ObjectKnowledgeBase
                # This allows us to automatically infer the BoundingBox coordinates
                self.detect_object_from_object_knowledge = False

                # if detect_object_from_object_knowledge==True, this class will be looked up in the ObjectKnowledgeBase
                # and "detected". If it's False, this is only used to label the described region with that class.
                self.class_name = "unknown"

                # Shall we create a fixed Pose Annotation for the object?
                # Please note that poses are defined relative to the camera frame by default
                # Must be True if self.detect_object_from_object_knowledge is True
                self.create_pose_annotation = False
                self.pose_use_euler_angles = True

                # Poses are relative to world instead of camera frame
                self.pose_in_world_coordinates = False

                # If this is a true, a mask based on the ROI will be generated that marks every pixel as ON
                self.create_mask = True

                self.position_x = 0.0
                self.position_y = 0.0
                self.position_z = 0.0

                # If self.pose_use_euler_angles is true, x,y,z will be used for the euler angles
                # Otherwise, x,y,z,w is used as a quaternion
                self.rotation_x = 0.0
                self.rotation_y = 0.0
                self.rotation_z = 0.0
                self.rotation_w = 1.0

                # If you use ObjectKnowledge to generate the detection, provide the knowledge base here
                self.object_knowledge_base_ros_package = "robokudo"
                self.object_knowledge_base_name = "object_knowledge_iai_kitchen"

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def dyn_rec_callback(self, config, level):
        """Dynamic reconfigure callback to update detector parameters.
        
        :param config: New parameter configuration
        :type config: dict
        :param level: Reconfiguration level
        :type level: int
        :return: Updated configuration
        :rtype: dict
        """
        rospy.loginfo("Received reconf call: " + str(config))
        self.descriptor.parameters.bounding_box_x = config['bounding_box_x']
        self.descriptor.parameters.bounding_box_y = config['bounding_box_y']
        self.descriptor.parameters.bounding_box_width = config['bounding_box_width']
        self.descriptor.parameters.bounding_box_height = config['bounding_box_height']
        self.descriptor.parameters.class_name = config['class_name']
        self.descriptor.parameters.detect_object_from_object_knowledge = config['detect_object_from_object_knowledge']

        self.descriptor.parameters.create_pose_annotation = config['create_pose_annotation']
        self.descriptor.parameters.pose_in_world_coordinates = config['pose_in_world_coordinates']
        self.descriptor.parameters.pose_use_euler_angles = config['pose_use_euler_angles']
        self.descriptor.parameters.position_x = config['position_x']
        self.descriptor.parameters.position_y = config['position_y']
        self.descriptor.parameters.position_z = config['position_z']
        self.descriptor.parameters.rotation_x = config['rotation_x']
        self.descriptor.parameters.rotation_y = config['rotation_y']
        self.descriptor.parameters.rotation_z = config['rotation_z']
        self.descriptor.parameters.rotation_w = config['rotation_w']

        return config

    def __init__(self, name="StaticObjectDetector", descriptor=Descriptor()):
        """Default construction. Minimal one-time init!
        
        Sets up dynamic reconfigure server and configures all adjustable parameters.
        
        :param name: Name of the annotator instance, defaults to "StaticObjectDetector"
        :type name: str
        :param descriptor: Configuration descriptor, defaults to Descriptor()
        :type descriptor: StaticObjectDetectorAnnotator.Descriptor
        """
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
        self.ddynrec.add_variable("detect_object_from_object_knowledge",
                                  "Use ObjectKnowledgeBase for object detection",
                                  self.descriptor.parameters.detect_object_from_object_knowledge)

        self.ddynrec.add_variable("class_name", "Classname of detected object",
                                  self.descriptor.parameters.class_name, "unknown")

        self.ddynrec.add_variable("create_pose_annotation", "Create Pose Annotation from Pose values",
                                  self.descriptor.parameters.create_pose_annotation)
        self.ddynrec.add_variable("pose_use_euler_angles",
                                  "Interpret Rotation values as Euler Angles (or Quat if false) ",
                                  self.descriptor.parameters.pose_use_euler_angles)
        self.ddynrec.add_variable("pose_in_world_coordinates", "Pose is defined in world coordinates",
                                  self.descriptor.parameters.pose_in_world_coordinates)

        # In euler mode, we can rotate by max 2*math.pi =~ 6.5
        self.ddynrec.add_variable("position_x", "Pose.Position.X", self.descriptor.parameters.position_x, -12, 12)
        self.ddynrec.add_variable("position_y", "Pose.Position.Y", self.descriptor.parameters.position_y, -12, 12)
        self.ddynrec.add_variable("position_z", "Pose.Position.Z", self.descriptor.parameters.position_z, -12, 12)
        self.ddynrec.add_variable("rotation_x", "Pose.Rotation.X", self.descriptor.parameters.rotation_x, -6.5, 6.5)
        self.ddynrec.add_variable("rotation_y", "Pose.Rotation.Y", self.descriptor.parameters.rotation_y, -6.5, 6.5)
        self.ddynrec.add_variable("rotation_z", "Pose.Rotation.Z", self.descriptor.parameters.rotation_z, -6.5, 6.5)
        self.ddynrec.add_variable("rotation_w", "Pose.Rotation.W", self.descriptor.parameters.rotation_w, -6.5, 6.5)

        self.ddynrec.start(self.dyn_rec_callback)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def update(self):
        """Process current scene to detect configured static objects.
        
        Steps:
        
        * Gets current color image, depth image and point cloud
        * If using object knowledge, validates object class exists
        * Scales color image to match depth image
        * Creates object hypothesis with:
          
          * Bounding box from configuration or object knowledge
          * Pose annotation if enabled
          * Point cloud from ROI
          * Mask if enabled
        
        :return: SUCCESS if detection completed, FAILURE if required transforms not found
        :rtype: py_trees.Status
        :raises Exception: If camera parameters are invalid or missing
        """
        start_timer = default_timer()

        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        self.depth = self.get_cas().get(CASViews.DEPTH_IMAGE)
        self.cloud = self.get_cas().get(CASViews.CLOUD)
        self.cam_intrinsics = copy.deepcopy(self.get_cas().get(CASViews.CAM_INTRINSIC))

        if self.descriptor.parameters.detect_object_from_object_knowledge:
            self.object_kb = robokudo.utils.knowledge.load_object_knowledge_base(self)

            # Do some sanity checks and quit early if necessary
            if self.descriptor.parameters.class_name not in self.object_kb.entries:
                self.feedback_message = f"Couldn't find {self.descriptor.parameters.class_name} in Object Knowledgebase"
                return py_trees.Status.SUCCESS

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

        if self.descriptor.parameters.pose_in_world_coordinates:
            try:
                cam_to_world_transform = self.get_cas().get(CASViews.VIEWPOINT_CAM_TO_WORLD)
            except:
                self.rk_logger.warning("Couldn't find viewpoint in the CAS")
                return py_trees.Status.FAILURE

            assert (isinstance(cam_to_world_transform, robokudo.types.tf.StampedTransform))

        # Cluster creation
        # Here we'll exploit, that the depth creation in open3d will ignore depth values of 0
        # https://github.com/isl-org/Open3D/issues/1662
        color_rgb = cv2.cvtColor(resized_color, cv2.COLOR_BGR2RGB)

        object_hypotheses = []

        # Create object hypothesis
        # Add each cluster to CAS
        object_hypothesis = robokudo.types.scene.ObjectHypothesis()
        object_hypothesis.id = 0
        object_hypothesis.source = self.name

        # In the next step, we'll decide how to derive some of the Object Hypothesis attributes
        # When using ObjectKnowledge, we can calculate the pose of the object and based on its apriori known
        # dimensions we can generate its bounding box in the scene.
        # Based on this, we can calculate the ROI and the object cloud
        #
        # In the other case, we simply use the configured ROI information and derive the cloud from that.
        if self.descriptor.parameters.detect_object_from_object_knowledge:
            class_name = self.descriptor.parameters.class_name
            object_knowledge = self.object_kb.entries[class_name]
            pose_annotation = self.create_pose_annotation()
            transform = robokudo.utils.type_conversion.get_transform_matrix_from_pose_annotation(pose_annotation)

            obb = robokudo.utils.knowledge.get_obb_for_object_and_transform(object_knowledge, transform)
            corner_points = robokudo.utils.o3d_helper.get_2d_bounding_rect_from_3d_bb(self.get_cas(), obb)

            image_height = self.get_cas().get(CASViews.COLOR_IMAGE).shape[0]
            image_width = self.get_cas().get(CASViews.COLOR_IMAGE).shape[1]

            if not robokudo.utils.cv_helper.sanity_checks_bounding_rects(corner_points, image_width, image_height):
                self.rk_logger.info("ROI of object would be out of camera frame. Skipping ...")
                return py_trees.Status.SUCCESS

            corner_points = robokudo.utils.cv_helper.clamp_bounding_rect(corner_points, image_width=image_width,
                                                                         image_height=image_height)

            roi = robokudo.types.cv.ImageROI()
            roi.roi.pos.x = corner_points[0]
            roi.roi.pos.y = corner_points[1]
            roi.roi.width = corner_points[2]
            roi.roi.height = corner_points[3]
            object_hypothesis.roi = roi
            object_hypothesis.points = self.cloud.crop(obb)
        else:
            object_hypothesis.points = self.get_cloud_from_2d_bb_roi(color_rgb)
            # Use the non-scaled BB coordinates relative to the color image
            object_hypothesis.roi.roi.pos.x = self.descriptor.parameters.bounding_box_x
            object_hypothesis.roi.roi.pos.y = self.descriptor.parameters.bounding_box_y
            object_hypothesis.roi.roi.width = self.descriptor.parameters.bounding_box_width
            object_hypothesis.roi.roi.height = self.descriptor.parameters.bounding_box_height

        if self.descriptor.parameters.create_pose_annotation:
            pose_annotation = self.create_pose_annotation()
            object_hypothesis.annotations.append(pose_annotation)

        object_hypothesis.point_indices = None  # TODO?

        if self.descriptor.parameters.create_mask:
            object_hypothesis.roi.mask = np.ones((object_hypothesis.roi.roi.height,
                                                  object_hypothesis.roi.roi.width), dtype=np.uint8) * 255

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
        self.get_annotator_output_struct().set_geometries(object_hypothesis.points)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS

    def create_pose_annotation(self):
        """Create a pose annotation from configured parameters.
        
        Generates a pose annotation using either:
        
        * Euler angles if pose_use_euler_angles is True
        * Quaternion values if pose_use_euler_angles is False
        
        :return: Pose annotation with configured position and orientation
        :rtype: robokudo.types.annotation.PoseAnnotation
        """
        pose_annotation = robokudo.types.annotation.PoseAnnotation()
        pose_annotation.source = 'StaticObjectDetectorAnnotator'

        if self.descriptor.parameters.pose_in_world_coordinates:
            cam_to_world_transform = self.get_cas().get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

            cam_to_world_transform_matrix = robokudo.utils.transform.get_transform_matrix_from_q(
                cam_to_world_transform.rotation,
                cam_to_world_transform.translation)
            transform_matrix = numpy.linalg.inv(cam_to_world_transform_matrix)

            # Check if we use Euler Angles/RPY before creating the transform
            rotation_list = self.get_rotation_list_based_on_parameters()

            object_transform_in_world = robokudo.utils.transform.get_transform_matrix_from_q(
                numpy.array(rotation_list),
                numpy.array([self.descriptor.parameters.position_x,
                             self.descriptor.parameters.position_y, self.descriptor.parameters.position_z]))

            pose_in_cam = transform_matrix @ object_transform_in_world
            pose_annotation.translation = list(
                robokudo.utils.transform.get_translation_from_transform_matrix(pose_in_cam))
            pose_annotation.rotation = list(
                robokudo.utils.transform.get_quaternion_from_transform_matrix(pose_in_cam))

            return pose_annotation

        # creates a PoseAnnotation
        pose_annotation.translation = [self.descriptor.parameters.position_x,
                                       self.descriptor.parameters.position_y, self.descriptor.parameters.position_z]
        pose_annotation.rotation = self.get_rotation_list_based_on_parameters()

        return pose_annotation

    def get_rotation_list_based_on_parameters(self):
        """Get rotation values based on configuration.
        
        :return: List of rotation values (either Euler angles or quaternion)
        :rtype: list[float]
        """
        rotation_list = None
        if self.descriptor.parameters.pose_use_euler_angles:
            rot_matrix = get_rotation_matrix_from_euler_angles(self.descriptor.parameters.rotation_x,
                                                               self.descriptor.parameters.rotation_y,
                                                               self.descriptor.parameters.rotation_z)
            rotation_list = list(
                robokudo.utils.transform.get_quaternion_from_rotation_matrix(rot_matrix))
        else:
            # Interpret values directly as a quaternion
            rotation_list = [self.descriptor.parameters.rotation_x,
                             self.descriptor.parameters.rotation_y,
                             self.descriptor.parameters.rotation_z,
                             self.descriptor.parameters.rotation_w]
        return rotation_list

    def get_cloud_from_2d_bb_roi(self, color_rgb):
        """Extract point cloud data from 2D bounding box region.
        
        :param color_rgb: RGB color image
        :type color_rgb: numpy.ndarray
        :return: Point cloud for the ROI
        :rtype: open3d.geometry.PointCloud
        """
        mask = np.zeros_like(self.depth, dtype=np.uint8)
        x1 = self.descriptor.parameters.bounding_box_x
        x2 = self.descriptor.parameters.bounding_box_x + self.descriptor.parameters.bounding_box_width
        y1 = self.descriptor.parameters.bounding_box_y
        y2 = self.descriptor.parameters.bounding_box_y + self.descriptor.parameters.bounding_box_height
        # Respect possible color2depth scaling also for BoundingBox coordinates
        color2depth_ratio = self.get_cas().get(robokudo.cas.CASViews.COLOR2DEPTH_RATIO)
        (sx1, sy1) = robokudo.utils.cv_helper.get_scale_coordinates(color2depth_ratio, (x1, y1))
        (sx2, sy2) = robokudo.utils.cv_helper.get_scale_coordinates(color2depth_ratio, (x2, y2))
        mask[int(sy1): int(sy2), int(sx1): int(sx2)] = 255
        cloud = robokudo.utils.o3d_helper.get_cloud_from_rgb_depth_and_mask(color_rgb, self.depth,
                                                                            mask, self.cam_intrinsics,
                                                                            mask_true_val=255)
        return cloud
