from dataclasses import dataclass
from typing import Callable, Any

from rclpy.logging import get_logger
from semantic_world.connections import Connection6DoF
from semantic_world.geometry import BoundingBox
from semantic_world.geometry import Shape as ShapeSW
from semantic_world.prefixed_name import PrefixedName
from semantic_world.world import World
from semantic_world.world_entity import Body, View

import robokudo.types.cv
from robokudo.types.annotation import Classification, Shape, SemanticColor, ColorHistogram, BoundingBox3DAnnotation, \
    PoseAnnotation
from robokudo.types.core import Annotation
from robokudo.types.scene import ObjectHypothesis, HumanHypothesis, RegionHypothesis


@dataclass(unsafe_hash=True)
class ObjectView(View):
    """The semantic world representation of a RoboKudo ObjectHypothesis.

    :type body: Body
    :param body: The body that this view extends semantically.
    :type points: list
    :param points: The points of the ObjectHypothesis.
    :type point_indices: list
    :param point_indices: The point indices of the ObjectHypothesis.
    :type roi: robokudo.types.cv.ImageROI
    :param roi: The ROI of the ObjectHypothesis.
    """
    body: Body
    points: list
    point_indices: list
    roi: robokudo.types.cv.ImageROI  # TODO: Will this have to be converted further?


@dataclass(unsafe_hash=True)
class ClassificationView(View):
    """The semantic world representation of a RoboKudo Classification annotation."""
    body: Body
    classification_type: str
    classname: str
    confidence: float
    class_id: int


@dataclass(unsafe_hash=True)
class ColorHistogramView(View):
    """The semantic world representation of a RoboKudo ColorHistogram annotation."""
    body: Body
    hist: Any  # TODO: Type properly
    normalized: bool


@dataclass(unsafe_hash=True)
class SemanticColorView(View):
    """The semantic world representation of a RoboKudo SemanticColor annotation."""
    body: Body
    color: str
    ratio: float


@dataclass(unsafe_hash=True)
class ShapeView(View):
    """The semantic world representation of a RoboKudo Shape annotation."""
    body: Body
    type: str
    inliers: list


class SemanticWorldAdapter:
    """A conversion adapter to convert objects from RoboKudo to Semantic World."""

    def __init__(self):
        """Constructs a new SemanticWorldAdapter."""
        self.world = World()  # Adapter holds the main world instance
        self.root = Body(name=PrefixedName(name='root', prefix='world'))  # Use Prefix "RoboKudo"?

        # Map of annotator type to shape conversion function
        self.ann_to_shape_map: dict[type, Callable[[Annotation], ShapeSW]] = {  # type: ignore[assignment]
            BoundingBox3DAnnotation: self.boundingbox3d_to_sw_shape,
        }

        # Map of annotator type to view conversion function
        self.ann_to_view_map: dict[type, Callable[[Body, int, Annotation], View]] = {  # type: ignore[assignment]
            Classification: self.classification_to_sw_view,
            ColorHistogram: self.color_histogram_to_sw_view,
            SemanticColor: self.semantic_color_to_sw_view,
            Shape: self.shape_to_sw_view
        }

        self.rk_logger = get_logger(robokudo.defs.PACKAGE_NAME)

    def reset(self) -> None:
        self.world = World()
        self.root = Body(name=PrefixedName(name='root', prefix='world'))  # Use Prefix "RoboKudo"?

    def apply_diffs(self, diffs: list) -> None:
        pass

    def can_convert_to_shape(self, annotation: type) -> bool:
        """Checks whether it is possible to convert the given type to a Shape using the adapter.

        :type annotation: type
        :param annotation: The annotation type for which to check.
        :rtype: bool
        :returns: Whether the annotation can be converted to a Shape using the adapter.
        """
        return type(annotation) in self.ann_to_shape_map

    def convert_to_shape(self, annotation: Annotation) -> ShapeSW:
        """Converts the given annotation to a Shape.

        :type annotation: Annotation
        :param annotation: The annotation to convert.
        :rtype: Shape The converted annotation.
        :returns: The annotation as its Shape representation.
        """
        constr = self.ann_to_shape_map.get(type(annotation), None)
        if constr is None:
            raise ValueError(f"no converter available for {type(annotation)}")
        return constr(annotation)

    def can_convert_to_view(self, annotation: type) -> bool:
        """Checks whether it is possible to convert the given type to a View using the adapter.

        :type annotation: type
        :param annotation: The annotation type for which to check.
        :rtype: bool Whether the annotation can be converted to a View using the adapter.
        :returns: Whether the annotation can be converted to a View using the adapter.
        """
        return type(annotation) in self.ann_to_view_map

    def convert_to_view_on(self, body: Body, identifier: int, annotation: Annotation) -> View:
        """Converts the given annotation to a View.

        :type body: Body
        :param body: The body to create the view on.
        :type identifier: int
        :param identifier: A unique id for the PrefixedName of the view.
        :type annotation: Annotation
        :param annotation: The annotation to convert to a View on the body.
        :rtype: View
        :returns: The annotation as its View representation.
        """
        constr = self.ann_to_view_map.get(type(annotation), None)
        if constr is None:
            raise ValueError(f"no converter available for {type(annotation)}")
        return constr(body, identifier, annotation)

    def object_hypothesis_to_sw(self, oh: ObjectHypothesis) -> bool:
        """Converts an object hypothesis and all its annotations to a Views and Shapes and adds them to the world.

        :type oh: ObjectHypothesis
        :param oh: The object hypothesis to convert.
        :rtype: bool
        :returns: Whether the world is still valid after conversion.
        """
        views = []
        shapes = []

        # An object is represented through a body
        body = Body(
            name=PrefixedName(f"{oh.id}", prefix="robokudo"),
            visual=[],
            collision=[]
        )

        # An ObjectView adds more information about the object and its type
        view = ObjectView(
            name=PrefixedName(f"{body.name.name}-Object-{oh.source}", prefix="robokudo"),
            body=body,
            points=oh.points,
            point_indices=oh.point_indices,
            roi=oh.roi,
        )
        views.append(view)

        # Convert all annotations if possible
        for identifier, annotation in enumerate(oh.annotations):
            if self.can_convert_to_shape(annotation):
                shape = self.convert_to_shape(annotation=annotation)
                shapes.append(shape)
            elif self.can_convert_to_view(annotation):
                self.rk_logger.info(f"converting {type(annotation)} ({identifier})")
                view = self.convert_to_view_on(body=body, identifier=identifier, annotation=annotation)
                views.append(view)

        body.visual = shapes  # TODO: Shapes => visual or Shapes => collision?

        with self.world.modify_world():
            # Add the Object itself
            self.world.add_body(body)
            c_root_oh = Connection6DoF(parent=self.root, child=body, _world=self.world)
            self.world.add_connection(c_root_oh)

            # Add views for the annotations
            for view in views:
                self.world.add_view(view)

        return self.world.validate()

    def human_hypothesis_to_sw(self, human_hypo: HumanHypothesis) -> bool:
        """Converts a human hypothesis and all its annotations to a Views and Shapes and adds them to the world."""
        raise NotImplementedError()

    def region_hypothesis_to_sw(self, region_hypo: RegionHypothesis) -> bool:
        """Converts a region hypothesis and all its annotations to a Views and Shapes and adds them to the world."""
        raise NotImplementedError()

    @staticmethod
    def classification_to_sw_view(body: Body, identifier: int, classification: Classification) -> ClassificationView:
        """Converts a classification annotation to a Semantic World View on a body.

        :type body: Body
        :param body: The body to create the view on.
        :type identifier: int
        :param identifier: A unique id for the PrefixedName of the view.
        :type classification: Classification
        :param classification: The classification annotation to create a view from.
        :rtype: ClassificationView
        :returns: A ClassificationView on the body.
        """
        return ClassificationView(
            body=body,
            name=PrefixedName(f"{body.name.name}-Classification-{identifier}-{classification.source}",
                              prefix="robokudo"),
            classification_type=classification.type,
            classname=classification.name,
            confidence=classification.confidence,
            class_id=classification.class_id
        )

    @staticmethod
    def color_histogram_to_sw_view(body: Body, identifier: int, color_histogram: ColorHistogram) -> ColorHistogramView:
        """Converts a color histogram annotation to a Semantic World View on a body.

        :type body: Body
        :param body: The body to create the view on.
        :type identifier: int
        :param identifier: A unique id for the PrefixedName of the view.
        :type color_histogram: ColorHistogram
        :param color_histogram: The color histogram annotation to create a view from.
        :rtype: ColorHistogramView A Semantic World View on the body.
        :return: A ColorHistogramView on the body.
        """
        return ColorHistogramView(
            body=body,
            name=PrefixedName(f"{body.name.name}-ColorHistogram-{identifier}-{color_histogram.source}",
                              prefix="robokudo"),
            hist=color_histogram.hist,
            normalized=color_histogram.normalized
        )

    @staticmethod
    def semantic_color_to_sw_view(body: Body, identifier: int, semantic_color: SemanticColor) -> SemanticColorView:
        """Converts a semantic color annotation to a Semantic World View on a body.

        :type body: Body
        :param body: The body to create the view on.
        :type identifier: int
        :param identifier: A unique id for the PrefixedName of the view.
        :type semantic_color: SemanticColor
        :param semantic_color: The color annotation to create a view from.
        :rtype: SemanticColorView
        :return: A SemanticColorView on the body.
        """
        return SemanticColorView(
            body=body,
            name=PrefixedName(f"{body.name.name}-SemanticColor-{identifier}-{semantic_color.source}",
                              prefix="robokudo"),
            color=semantic_color.color,
            ratio=semantic_color.ratio
        )

    @staticmethod
    def shape_to_sw_view(body: Body, identifier: int, shape: Shape) -> ShapeView:
        """Converts a shape annotation to a Semantic World View on a body.

        :type body: Body
        :param body: The body to create the view on.
        :type identifier: int
        :param identifier: A unique id for the PrefixedName of the view.
        :type shape: Shape
        :param shape: The shape annotation to create a view from.
        :rtype: ShapeView
        :return: A ShapeView on the body.
        """
        return ShapeView(
            body=body,
            name=PrefixedName(f"{body.name.name}-Shape-{identifier}-{shape.source}", prefix="robokudo"),
            type=shape.type,
            inliers=shape.inliers,
        )

    @staticmethod
    def boundingbox3d_to_sw_shape(bbox: BoundingBox3DAnnotation) -> BoundingBox:
        """"""
        # TODO: Convert to extra bbox class or just BoundingBox provided by SW?
        pose_x, pose_y, pose_z = bbox.pose.translation
        rot_x, rot_y, rot_z = bbox.pose.rotation

        min_x = pose_x
        min_y = pose_y
        min_z = pose_z

        max_x = pose_x + bbox.x_length
        max_y = pose_y + bbox.y_length
        max_z = pose_z + bbox.z_length

        return BoundingBox(
            min_x=min_x,
            min_y=min_y,
            min_z=min_z,
            max_x=max_x,
            max_y=max_y,
            max_z=max_z
        )

    @staticmethod
    def pose_to_sw_shape(pose: PoseAnnotation) -> ShapeSW:
        """"""
        # TODO: Can a pose be converted on its own?
        # Pose only provides an origin
        # SW Collisions require a shape too
        # Maybe just convert to a TransformationMatrix and add to a shape?
        raise NotImplementedError()
