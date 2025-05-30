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

import robokudo.types.core
import robokudo.types.annotation
import robokudo.types.cv


class AnalyzableAnnotation(robokudo.types.core.IdentifiableAnnotation):
    """Base class for analyzable scene elements.

    Represents entities in the scene that require further analysis. Examples include:
    
    * Detected objects
    * Detected humans
    * Object subparts
    * Object features

    Analyzable elements can have:
    
    * Their own annotations
    * 3D point clouds
    * Image regions of interest (ROIs)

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

    Extends ObjectHypothesis with human-specific aspects. The semantics of
    points, centroid and roi differ from ObjectHypothesis:

    * They should contain the maximum detected region of the person
    * For face detection only, they represent the face ROI
    * For full body + face detection, they represent the union of all detections

    The class emphasizes using annotations for specific features like:
    
    * Body parts
    * Activities
    * Facial features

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


class RegionHypothesis(AnalyzableAnnotation, robokudo.types.core.Nameable):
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


class ParthoodHypothesis(AnalyzableAnnotation, robokudo.types.core.Nameable):
    """Base class for part-whole relationships in objects.

    Represents parts of objects, primarily:
    
    * Features (e.g., logos, markings)
    * Components (e.g., control units, handles)

    Remains a hypothesis due to potential pose estimation errors.
    For example, a 180-degree error in pose could incorrectly locate
    front-facing features.

    Combines analyzable and nameable capabilities.
    """

    def __init__(self):
        """Initialize parthood hypothesis."""
        super().__init__()


class ParthoodComponentHypothesis(ParthoodHypothesis):
    """Hypothesis about a component part of an object.

    Represents structural or functional components like:
    
    * Control units
    * Mechanical parts
    * Removable elements
    """

    def __init__(self):
        """Initialize component hypothesis."""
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

    Used to mark whether a region in space is occupied by something.

    :ivar occupied: Whether the region is occupied
    :type occupied: bool
    """

    def __init__(self):
        """Initialize occupancy annotation as unoccupied."""
        super().__init__()
        self.occupied = False
