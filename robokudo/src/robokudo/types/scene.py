"""Scene representation types for Robokudo.

This module provides types for representing and analyzing elements in a scene.
It includes types for:

* Analyzable scene elements
* Object and human hypotheses
* Region definitions
* Part-whole relationships
* Occupancy annotations

The types support 3D point clouds, image ROIs, and nested annotations.
"""

import robokudo.types.annotation
import robokudo.types.core
import robokudo.types.cv


class AnalyzableAnnotation(robokudo.types.core.IdentifiableAnnotation):
    """
    An Annotation that describes an entity observed in the scene, that shall be analyzed further.
    This is considered as a super class for everything that could potentially be necessary to look at.
    Examples for this are: Detected objects, Detected humans, but also subparts of detected objects.
    The latter includes specific features of an object or subcomponents that need their individual analysis.

    Analyzables can get their own Annotations, might have 3D/6D points and their own ROI.

    :ivar annotations: List of associated annotations
    :type annotations: list
    :ivar points: Point cloud data
    :type points: o3d.geometry.PointCloud
    :ivar point_indices: Indices into point cloud
    :type point_indices: list
    :ivar roi: Image region of interest
    :type roi: robokudo.types.cv.ImageROI
    """

    def __init__(self):
        """Initialize analyzable annotation with empty data structures."""
        super().__init__()
        self.annotations = []
        self.points = None  # o3d.geometry.PointCloud
        self.point_indices = []  # regular python list

        self.roi = robokudo.types.cv.ImageROI()


class ObjectHypothesis(AnalyzableAnnotation):
    """Hypothesis about an object in the scene.

    Basic object hypothesis without additional specialization.
    Inherits all capabilities from AnalyzableAnnotation.
    """

    def __init__(self):
        """Initialize object hypothesis."""
        super().__init__()


class HumanHypothesis(ObjectHypothesis):
    """Hypothesis about a human in the scene.

    In contrast to ObjectHypothesis, we have many different aspects on a Object to annotate.
    Therefore, the semantics of self.points, self.centroid and self.roi on this Hypothesis are a bit different.
    These variables should always contain the maximum region of the person we have been able to detect so far.
    Examples:
      - When running only a face detection, they should be adjusted to the ROI for the face.
      - When running a full body detection + face detection,
        they should be adjusted to everything the full body detection and the face recognition was able to see.
        Basically a Union over the ROIs generated for both.
    In general, PersonHypotheses should rely more on Annotations and also annotate the individual detected features,
    like body parts or activities.

    :ivar goal: Goal associated with the human
    :type goal: Any
    :ivar result: Result of human-related processing
    :type result: Any
    """

    def __init__(self):
        """Initialize human hypothesis with empty goal and result."""
        super().__init__()
        self.goal = None
        self.result = None


class RegionHypothesis(robokudo.types.core.IdentifiableAnnotation):
    """Hypothesis about a region in the scene.

    Represents a spatial region for analysis, not necessarily focused on a
    specific object. Examples include:

    * Space above furniture for free seat estimation
    * Volume of a sink for water level detection
    * Areas for activity recognition

    Combines analyzable and nameable capabilities.
    """

    def __init__(self):
        """Initialize region hypothesis."""
        super().__init__()
        self.annotations = []
        self.points = None  # o3d.geometry.PointCloud
        self.name = ""  # name of region


class RegionHypothesis(AnalyzableAnnotation, robokudo.types.core.Nameable):
    """
    A region in the scene. It doesn't necessarily focus on one specific object, but is rather used as a data structure
    to analyze a specific part of the 3d space. Examples: A region above a sofa for free seat estimation,
    the space of a sink to check if it is filled with water, etc.
    """

    def __init__(self):
        super().__init__()


class ParthoodHypothesis(AnalyzableAnnotation, robokudo.types.core.Nameable):
    """Base class for part-whole relationships in objects.

    This annotation can be used to represent parts of an object.
    We mainly refer to 'features' and 'components'.
    A logo at a specific place on an object would be a feature, while a control unit on an electrical device is
    a component.

    Parthood Annotations are still a Hypothesis, because due to bad pose estimation we might actually not
    refer to the correct region of the parthood. Example: Pose estimation is off by 180 degrees around the up-axis
    and you are referring to a feature on the front face of an object.
    """

    def __init__(self):
        super().__init__()


class ParthoodComponentHypothesis(ParthoodHypothesis):
    def __init__(self):
        super().__init__()


class ParthoodFeatureHypothesis(ParthoodHypothesis):
    """Hypothesis about a feature part of an object.

    Represents surface or visual features like:

    * Logos
    * Text
    * Decorative elements
    * Surface patterns
    """

    def __init__(self):
        """Initialize feature hypothesis."""
        super().__init__()


class OccupiedAnnotation(robokudo.types.core.Annotation):
    """Annotation indicating region occupancy.

    This annotation can be used to indicate that a region is occupied.

    :ivar occupied: Whether the region is occupied
    :type occupied: bool
    """

    def __init__(self):
        """Initialize occupancy annotation as unoccupied."""
        super().__init__()
        self.occupied = False
