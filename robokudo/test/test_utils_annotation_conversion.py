import numpy as np

from robokudo.types.annotation import PoseAnnotation, StampedPoseAnnotation, PositionAnnotation
from robokudo.utils.annotation_conversion import PoseAnnotationToStampedPoseAnnotationConverter, \
    PositionAnnotationToStampedPoseAnnotationConverter


class TestUtilsAnnotationConversion(object):
    def test_pose_annotation_to_stamped_pose_annotation_can_convert(self):
        convert = PoseAnnotationToStampedPoseAnnotationConverter()

        pose_annotation = PoseAnnotation()
        position_annotation = PositionAnnotation()

        assert convert.can_convert(pose_annotation, StampedPoseAnnotation) == True

        assert convert.can_convert(pose_annotation, PoseAnnotation) == False

        assert convert.can_convert(position_annotation, StampedPoseAnnotation) == False

    def test_pose_annotation_to_stamped_pose_annotation_convert(self):
        convert = PoseAnnotationToStampedPoseAnnotationConverter()

        pose_annotation = PoseAnnotation()
        pose_annotation.source = "some_weird_no_default_source"
        pose_annotation.rotation = np.random.rand(4)
        pose_annotation.translation = np.random.rand(3)

        stamped_pose_annotation = convert.convert(pose_annotation)

        assert stamped_pose_annotation.source == pose_annotation.source
        assert np.all(stamped_pose_annotation.rotation == pose_annotation.rotation)
        assert np.all(stamped_pose_annotation.translation == pose_annotation.translation)

    def test_position_annotation_to_stamped_pose_annotation_can_convert(self):
        convert = PositionAnnotationToStampedPoseAnnotationConverter()

        pose_annotation = PoseAnnotation()
        position_annotation = PositionAnnotation()

        assert convert.can_convert(position_annotation, StampedPoseAnnotation) == True

        assert convert.can_convert(pose_annotation, StampedPoseAnnotation) == False

        assert convert.can_convert(position_annotation, PoseAnnotation) == False

    def test_position_annotation_to_stamped_pose_annotation_convert(self):
        convert = PositionAnnotationToStampedPoseAnnotationConverter()

        pos_annotation = PositionAnnotation()
        pos_annotation.source = "some_weird_no_default_source"
        pos_annotation.translation = np.random.rand(3)

        stamped_pose_annotation = convert.convert(pos_annotation)

        assert stamped_pose_annotation.source == pos_annotation.source
        assert np.all(stamped_pose_annotation.translation == pos_annotation.translation)
