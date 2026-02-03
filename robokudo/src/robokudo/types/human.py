"""Human-related annotation types for Robokudo.

This module provides types for representing various aspects of human detection
and analysis in computer vision applications. It includes:

* Face detection results
* Facial expressions and mimics
* Human attributes
* Activity recognition
* Body keypoint detection

The types support both 2D and 3D representations where applicable.
"""
from dataclasses import dataclass, field

import robokudo.types.core
import robokudo.types.cv
import robokudo.types.tf


@dataclass
class FaceAnnotation(robokudo.types.cv.ImageROI, robokudo.types.cv.Points3D, robokudo.types.tf.Pose):
    """Face detection result combining 2D, 3D and pose information.

    Provides:
    * 2D region of interest in image
    * 3D point cloud of face
    * 6-DOF pose of face

    .. note::
       Does not contain identity information. Use Classification annotations
       on the parent HumanAnnotation for identity.
    """
    ...


@dataclass
class MimicAnnotation(robokudo.types.core.Annotation):
    """Facial expression or mimic detection result.

    Represents detected facial expressions or mimics.

    :ivar type: Type of expression/mimic detected
    :type type: str
    """
    type: str = str("")


@dataclass
class AttributeAnnotation(robokudo.types.core.Annotation):
    """Generic human attribute annotation.

    Used for various human attributes such as:
    * Age
    * Height
    * Clothing
    * Gender
    * Other physical or visual characteristics

    :ivar type: Type of attribute
    :type type: str
    """
    type: str = str("")


@dataclass
class ActivityAnnotation(robokudo.types.core.Annotation):
    """Human activity detection result.

    Represents detected human activities and their context.
    Can be subclassed for specific activity types.

    Examples:
    * Pointing
    * Waving
    * Walking
    * Sitting

    :ivar type: Type of activity detected
    :type type: str
    :ivar interaction_with: Target of interaction if applicable
    :type interaction_with: Any
    """
    type: str = str("")
    interaction_with = None


@dataclass
class KeypointAnnotation(robokudo.types.core.Annotation):
    """Human body keypoint detection result.

    Represents detected keypoints like:
    * Joint positions
    * Body part locations
    * Facial landmarks

    Supports both 2D and 3D keypoint types.

    :cvar KP_TYPE_2D: Identifier for 2D keypoint sets
    :type KP_TYPE_2D: str
    :cvar KP_TYPE_3D: Identifier for 3D keypoint sets
    :type KP_TYPE_3D: str
    :ivar keypoints: List of detected keypoints
    :type keypoints: list
    :ivar type: Type of keypoints (2D or 3D)
    :type type: str
    """

    KP_TYPE_2D = "2D"
    KP_TYPE_3D = "3D"

    keypoints: list = field(default_factory=list)
    type: str = None  # type of keypoints: e.g. 3D or 2D
