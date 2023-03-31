import robokudo.types.core
import robokudo.types.cv
import robokudo.types.tf


class FaceAnnotation(robokudo.types.cv.ImageROI, robokudo.types.cv.Points3D, robokudo.types.tf.Pose):
    """Defines a 2D and 3D ROI plus Pose for a detected face. Does not contain a classification.
    Please use a Classification Annotation on the HumanAnnotation to represent a class/human-individual."""
    def __init__(self):
        super().__init__()


class MimicAnnotation(robokudo.types.core.Annotation):
    def __init__(self):
        super().__init__()
        self.type = ""


class AttributeAnnotation(robokudo.types.core.Annotation):
    """A generic attribute Annotations for Humans. This could be age, size, clothing, etc."""

    def __init__(self):
        super().__init__()
        self.type = ""


class ActivityAnnotation(robokudo.types.core.Annotation):
    """Describes a potential Human Activity. Can also be subclassed for specific Activities."""
    def __init__(self):
        super().__init__()
        # Examples: Pointing, Waving, etc.
        self.type = ""
        # Activities might refer to something. Example pointing to a BAG at POSITION x,y,z.
        # This is therefore very application-specific
        self.interaction_with = None
