"""
This module provides conversion methods from Annotations to other types, such as ROS Message types.
It's mainly used to in the result generation to fill the query result from the available annotations,
hence it requires a target ObjectDesignator to act on.
"""
import copy
import logging
from abc import ABC, abstractmethod

import geometry_msgs.msg
from geometry_msgs.msg import Vector3

import robokudo.cas
import robokudo.types.annotation
import robokudo.types.core
import robokudo.types.cv
import robokudo_msgs.msg
from robokudo.cas import CASViews
from robokudo.types.annotation import *
from robokudo.utils.annotator_helper import transform_pose_from_cam_to_world
from robokudo_msgs.msg import ShapeSize


class Annotation2AnnotationConverter(ABC):
    @abstractmethod
    def can_convert(self, annotation, target_annotation_type) -> bool:
        pass

    @abstractmethod
    def convert(self, annotation: robokudo.types.core.Annotation,
                cas: robokudo.cas.CAS = None) -> robokudo.types.core.Annotation:
        pass


class Annotation2ODConverter(ABC):
    @abstractmethod
    def can_convert(self, annotation) -> bool:
        pass

    @abstractmethod
    def convert(self, annotation: robokudo.types.core.Annotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        pass


########################################
# Annotation 2 Annotation Converters
########################################

class PoseAnnotationToStampedPoseAnnotationConverter(Annotation2AnnotationConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation,
                    target_annotation_type: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, PoseAnnotation) and target_annotation_type == StampedPoseAnnotation

    def convert(self, annotation: robokudo.types.core.Annotation,
                cas: robokudo.cas.CAS = None) -> robokudo.types.annotation.StampedPoseAnnotation:
        spa = StampedPoseAnnotation()
        spa.source = annotation.source
        spa.translation = annotation.translation
        spa.rotation = annotation.rotation
        spa.source = annotation.source
        return spa


class PositionAnnotationToStampedPoseAnnotationConverter(Annotation2AnnotationConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation,
                    target_annotation_type: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, PositionAnnotation) and target_annotation_type == StampedPoseAnnotation

    def convert(self, annotation: robokudo.types.core.Annotation,
                cas: robokudo.cas.CAS = None) -> robokudo.types.core.Annotation:
        spa = StampedPoseAnnotation()
        spa.source = annotation.source
        spa.translation = annotation.translation
        spa.rotation = [0, 0, 0, 1]
        return spa


########################################
# Annotation 2 ObjectDesignator Converters
########################################

class SemanticColor2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, SemanticColor)

    def convert(self, annotation: robokudo.types.core.Annotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        object_designator.color.append(annotation.color)


class Classification2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, Classification)

    def convert(self, annotation: robokudo.types.core.Annotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        object_designator.type = annotation.classname


# class PoseBase2ODConverter(Annotation2ODConverter):
#    def transform_cam_pose_to_world_pose(self,
#                                         annotation: robokudo.types.core.Annotation,
#                                         cas: robokudo.cas.CAS) -> robokudo.types.annotation.PoseAnnotation:
#        return transform_pose_from_cam_to_world(cas, annotation)
#
#    def pose_stamped_from_pose_annotation(self,
#                                          pose_annotation: robokudo.types.annotation.PoseAnnotation
#                                          ) -> geometry_msgs.msg.PoseStamped:
#        """
#        Convert a RoboKudo Pose Annotation to a ROS-style PoseStamped.
#        Be warned though, that we don't know anything about the header/frame, because the normal annotation
#        doesn't carry this information.
#
#        :param pose_annotation:
#        :return: geometry_msgs.msg.PoseStamped with only the position and rotation information from pose_annotation
#        """
#
#        ps = geometry_msgs.msg.PoseStamped()
#        ps.pose.position.x = pose_annotation.translation[0]
#        ps.pose.position.y = pose_annotation.translation[1]
#        ps.pose.position.z = pose_annotation.translation[2]
#
#        ps.pose.orientation.x = pose_annotation.rotation[0]
#        ps.pose.orientation.y = pose_annotation.rotation[1]
#        ps.pose.orientation.z = pose_annotation.rotation[2]
#        ps.pose.orientation.w = pose_annotation.rotation[3]
#        return ps


# class PoseInCamConverter(PoseBase2ODConverter):
#    def can_convert(self, annotation) -> bool:
#        return isinstance(annotation, PoseAnnotation)
#
#    def convert(self, annotation: robokudo.types.core.Annotation, cas: robokudo.cas.CAS,
#                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
#        """
#        :param annotation:
#        :param cas:
#        :param object_designator:
#        :return:
#        """
#        ps = geometry_msgs.msg.PoseStamped()
#
#        # TODO create PoseStamped and add it to the list
#
#        # We assume that the pose annotation is in CAMERA coordinates
#        ps.header = copy.deepcopy(cas.get(robokudo.cas.CASViews.CAM_INFO).header)
#
#        object_designator.pose.append(ps)
#        object_designator.pose_source.append(annotation.source)

class StampedPose2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation) -> bool:
        return isinstance(annotation, StampedPoseAnnotation)

    def convert(self, annotation: StampedPoseAnnotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        ps = geometry_msgs.msg.PoseStamped()
        ps.pose.position.x = annotation.translation[0]
        ps.pose.position.y = annotation.translation[1]
        ps.pose.position.z = annotation.translation[2]

        ps.pose.orientation.x = annotation.rotation[0]
        ps.pose.orientation.y = annotation.rotation[1]
        ps.pose.orientation.z = annotation.rotation[2]
        ps.pose.orientation.w = annotation.rotation[3]

        ps.header.frame_id = annotation.frame
        ps.header.stamp.sec = annotation.timestamp

        object_designator.pose.append(ps)
        object_designator.pose_source.append(annotation.source)


class Pose2ODConverter(StampedPose2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, PoseAnnotation)

    def convert(self, annotation: robokudo.types.core.Annotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        use_cam_coords = cas.get(CASViews.VIEWPOINT_CAM_TO_WORLD) is None
        if use_cam_coords:
            pose_annotation = annotation
        else:
            pose_annotation = transform_pose_from_cam_to_world(cas, annotation)

        # First, convert the PoseAnnotation to a StampedPose
        converter = PoseAnnotationToStampedPoseAnnotationConverter()
        spa = converter.convert(pose_annotation)
        # Fill the missing header information
        spa.timestamp = cas.get(CASViews.CAM_INFO).header.stamp.sec

        # For the frame, check if we should return cam or world coordinates based on the previous check
        if use_cam_coords:
            spa.frame = cas.get(CASViews.CAM_INFO).header.frame_id
        else:
            spa.frame = 'map'

        # Second, do the actual conversion and place info in ObjectDesignator
        # self.stamped_pose_converter.convert(spa, cas, object_designator)
        super().convert(spa, cas, object_designator)


class Position2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, PositionAnnotation)

    def convert(self, annotation: robokudo.types.annotation.PositionAnnotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        pos = PoseAnnotation()
        pos.source = annotation.source
        pos.translation.insert(0, annotation.translation[0])
        pos.translation.insert(1, annotation.translation[1])
        pos.translation.insert(2, annotation.translation[2])

        pos.rotation.insert(0, 0)
        pos.rotation.insert(1, 0)
        pos.rotation.insert(2, 0)
        pos.rotation.insert(3, 1)

        pose_map = transform_pose_from_cam_to_world(cas, pos)

        # Must be a PoseStamped due to type specification in ros message
        ps = geometry_msgs.msg.PoseStamped()
        ps.pose.position.x = pose_map.translation[0]
        ps.pose.position.y = pose_map.translation[1]
        ps.pose.position.z = pose_map.translation[2]

        ps.pose.orientation.x = pose_map.rotation[0]
        ps.pose.orientation.y = pose_map.rotation[1]
        ps.pose.orientation.z = pose_map.rotation[2]
        ps.pose.orientation.w = pose_map.rotation[3]

        # We assume that the pose annotation is in CAMERA coordinates
        ps.header = copy.deepcopy(cas.get(CASViews.CAM_INFO).header)
        ps.header.frame_id = 'map'
        object_designator.pose.append(ps)

        object_designator.pose_source.append(annotation.source)


class StampedPosition2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, StampedPositionAnnotation)

    def convert(self, annotation: robokudo.types.annotation.StampedPositionAnnotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        # Create pose from position
        pos = PoseAnnotation()
        pos.source = annotation.source
        pos.translation.insert(0, annotation.translation[0])
        pos.translation.insert(1, annotation.translation[1])
        pos.translation.insert(2, annotation.translation[2])

        pos.rotation.insert(0, 0)
        pos.rotation.insert(1, 0)
        pos.rotation.insert(2, 0)
        pos.rotation.insert(3, 1)

        pose_map = transform_pose_from_cam_to_world(cas, pos)

        # Must be a PoseStamped due to type specification in ros message
        ps = geometry_msgs.msg.PoseStamped()
        ps.pose.position.x = pose_map.translation[0]
        ps.pose.position.y = pose_map.translation[1]
        ps.pose.position.z = pose_map.translation[2]

        ps.pose.orientation.x = pose_map.rotation[0]
        ps.pose.orientation.y = pose_map.rotation[1]
        ps.pose.orientation.z = pose_map.rotation[2]
        ps.pose.orientation.w = pose_map.rotation[3]

        # Keep stamp data
        ps.header.frame_id = annotation.frame
        ps.header.stamp.sec = annotation.timestamp

        object_designator.pose.append(ps)
        object_designator.pose_source.append(annotation.source)


class BoundingBox3DForShapeSizeConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, robokudo.types.cv.BoundingBox3D)

    def convert(self, annotation: robokudo.types.cv.BoundingBox3D, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        # TODO find a good decision criteria for size. This should be a semantic label! (small, large etc.)
        object_designator.size = f''
        vector = Vector3()
        vector.x = float(annotation.x_length)
        vector.y = float(annotation.y_length)
        vector.z = float(annotation.z_length)
        size = ShapeSize()
        size.dimensions = vector
        size.radius = float(0.0)
        object_designator.shape_size.append(size)


# class BoundingBox3DAnnotationForShapeSizeConverter(Annotation2ODConverter):
#     def can_convert(self, annotation: robokudo.types.annotation.BoundingBox3DAnnotation) -> bool:
#         return isinstance(annotation, robokudo.types.annotation.BoundingBox3DAnnotation)
#
#     def convert(self, annotation: robokudo.types.annotation.BoundingBox3DAnnotation, cas: robokudo.cas.CAS,
#                 object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
#         # TODO find a good decision criteria for size. This should be a semantic label! (small, large etc.)
#         object_designator.size = f''
#         vector = Vector3()
#         vector.x = float(annotation.x_length)
#         vector.y = float(annotation.y_length)
#         vector.z = float(annotation.z_length)
#         size = ShapeSize()
#         size.dimensions = vector
#         size.radius = float(0.0)
#         object_designator.shape_size.append(size)


class Shape2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, robokudo.types.annotation.Shape)

    def convert(self, annotation: robokudo.types.annotation.Shape, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        object_designator.shape.append(annotation.type)


class Cuboid2ODConverter(Shape2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, robokudo.types.annotation.Cuboid)

    def convert(self, annotation: robokudo.types.annotation.Cuboid, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        super().convert(annotation, cas, object_designator)


class Sphere2ODConverter(Shape2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, robokudo.types.annotation.Sphere)

    def convert(self, annotation: robokudo.types.annotation.Sphere, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        size = ShapeSize(
            radius=annotation.radius,
        )

        rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
        rk_logger.info(f"The center point of the Sphere annotation is currently not converted to OD.")

        object_designator.shape_size.append(size)
        super().convert(annotation, cas, object_designator)


class Location2ODConverter(Annotation2ODConverter):
    def can_convert(self, annotation: robokudo.types.core.Annotation) -> bool:
        return isinstance(annotation, robokudo.types.annotation.LocationAnnotation)

    def convert(self, annotation: robokudo.types.annotation.LocationAnnotation, cas: robokudo.cas.CAS,
                object_designator: robokudo_msgs.msg.ObjectDesignator) -> None:
        object_designator.location = annotation.name
