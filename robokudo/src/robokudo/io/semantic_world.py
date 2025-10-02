import copy
import dataclasses
import uuid

from robokudo.types.annotation import BoundingBox3DAnnotation
from robokudo.utils.annotator_helper import transform_pose_from_cam_to_world
from robokudo.utils.comparators import TranslationComparator, ClassnameComparator, HistogramComparator, \
    SemanticColorComparator, RoiComparator, AdditionalDataComparator, BboxComparator
from semantic_world.datastructures.prefixed_name import PrefixedName
from semantic_world.spatial_types import TransformationMatrix
from semantic_world.world import World
from semantic_world.world_description.connections import Connection6DoF
from semantic_world.world_description.geometry import Box, Shape, Color, Scale
from semantic_world.world_description.world_entity import Body, View


@dataclasses.dataclass(unsafe_hash=True)
class Cup(View):
    pass


@dataclasses.dataclass(unsafe_hash=True)
class Milk(View):
    pass


@dataclasses.dataclass(unsafe_hash=True)
class Bueno(View):
    pass


@dataclasses.dataclass(unsafe_hash=True)
class Salt(View):
    pass


@dataclasses.dataclass(unsafe_hash=True)
class Cornflakes(View):
    pass


@dataclasses.dataclass
class Object:
    data: dict


@dataclasses.dataclass
class TrackedObject:
    obj: Object
    body: Body
    views: list
    conns: list
    uid: uuid.UUID = dataclasses.field(default_factory=lambda: uuid.uuid4())


class AddBodyCommand:
    # def __init__(self, adapter: 'SemanticWorldAdapter', body: Body, connection):
    def __init__(self, adapter: 'SemanticWorldAdapter', body: Body):
        self.adapter = adapter
        self.body = body
        self.connection = None
        # self.connection = connection

    def apply(self, world):
        with self.adapter.world.modify_world():
            self.connection = Connection6DoF(parent=self.adapter.root, child=self.body, _world=self.adapter.world)
            self.adapter.world.add_connection(self.connection)

    def undo(self):
        with self.adapter.world.modify_world():
            self.adapter.world.remove_connection(self.connection)
            self.adapter.world.remove_kinematic_structure_entity(self.body)


class RemoveBodyCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', body: Body, connections):
        self.adapter = adapter
        self.body = body
        self.connections = connections

    def apply(self, world):
        with self.adapter.world.modify_world():
            for connection in self.connections:
                self.adapter.world.remove_connection(connection)
            self.adapter.world.remove_kinematic_structure_entity(self.body)

    def undo(self):
        with self.adapter.world.modify_world():
            for connection in self.connections:
                self.adapter.world.add_connection(connection)


class AddViewCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', view: View):
        self.adapter = adapter
        self.view = view

    def apply(self, world):
        with self.adapter.world.modify_world():
            self.adapter.world.add_view(self.view)

    def undo(self):
        with self.adapter.world.modify_world():
            self.adapter.world.remove_view(self.view)


class UpdateViewCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', old_view: View, new_view: View):
        self.adapter = adapter
        self.view = old_view
        self.old_view = copy.deepcopy(old_view)
        self.new_view = new_view

    def apply(self, world):
        # with self.adapter.world.modify_world():
        raise NotImplementedError("view updates are currently not implemented")

    def undo(self):
        # with self.adapter.world.modify_world():
        raise NotImplementedError("view updates are currently not implemented")


class RemoveViewCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', view: View):
        self.adapter = adapter
        self.view = view

    def apply(self, world):
        with self.adapter.world.modify_world():
            self.adapter.world.remove_view(self.view)

    def undo(self):
        with self.adapter.world.modify_world():
            self.adapter.world.add_view(self.view)


class AddCollisionCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', body: Body, new_collision: Shape):
        self.adapter = adapter
        self.body = body
        self.new_collision = new_collision

    def apply(self, world):
        with self.adapter.world.modify_world():
            self.body.collision.append(self.new_collision)

    def undo(self):
        with self.adapter.world.modify_world():
            self.body.collision.remove(self.new_collision)


class UpdateCollisionCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', old_collision: Shape, new_collision: Shape):
        self.adapter = adapter
        self.collision = old_collision
        self.old_collision = copy.deepcopy(old_collision)
        self.new_collision = new_collision

    def apply(self, world):
        with self.adapter.world.modify_world():
            self.collision.origin = self.new_collision.origin
        # TODO: There are more specific collisions that need updates for scale, color etc.

    def undo(self):
        with self.adapter.world.modify_world():
            self.collision.origin = self.old_collision.origin
        # TODO: There are more specific collisions that need updates for scale, color etc.


class RemoveCollisionCommand:
    def __init__(self, adapter: 'SemanticWorldAdapter', body: Body, old_collision: Shape):
        self.adapter = adapter
        self.body = body
        self.old_collision = old_collision

    def apply(self, world):
        with self.adapter.world.modify_world():
            self.body.collision.remove(self.old_collision)

    def undo(self):
        with self.adapter.world.modify_world():
            self.body.collision.append(self.old_collision)


class AddObjectDiff:
    def __init__(self, adapter: 'SemanticWorldAdapter', new_object: Object):
        self.adapter = adapter
        self.new_object = new_object
        self.tracked_object = self.adapter.object_to_tracked_object(new_object)

        self.commands = list()

        # self.commands.append(AddBodyCommand(self.adapter, self.tracked_object.body, self.tracked_object.conns[0]))
        self.commands.append(AddBodyCommand(self.adapter, self.tracked_object.body))

        # self.commands.append(
        # AddKinematicStructureEntityModification(kinematic_structure_entity=self.tracked_object.body))

        # conn_name = PrefixedName(name=f"{self.adapter.root.name.name}_{self.tracked_object.body.name.name}")

        # dofs = {}
        # for name in ["x", "y", "z", "qx", "qy", "qz", "qw"]:
        #     prefixed_name = PrefixedName(name=name, prefix=conn_name.name)
        #     dof = DegreeOfFreedom(name=prefixed_name)

        #     dofs[name] = dof

        #     self.commands.append(AddDegreeOfFreedomModification(dof=dof))

        # self.commands.append(AddConnectionModification(connection_factory=Connection6DoFFactory(
        #     name=conn_name,
        #     parent_name=self.adapter.root.name,
        #     child_name=self.tracked_object.body.name,
        #     origin_expression=TransformationMatrix(),
        #     x_name=dofs["x"].name,
        #     y_name=dofs["y"].name,
        #     z_name=dofs["z"].name,
        #     qx_name=dofs["qx"].name,
        #     qy_name=dofs["qy"].name,
        #     qz_name=dofs["qz"].name,
        #     qw_name=dofs["qw"].name
        # )))

        # self.commands.append(AddConnectionModification(connection_factory=Connection6DoFFactory.from_connection(
        #     connection=Connection(
        #         parent=self.adapter.root,
        #         child=self.tracked_object.body,
        #     )
        # )))

        for view in self.tracked_object.views:
            self.commands.append(AddViewCommand(self.adapter, view))

    def apply(self):
        with self.adapter.world.modify_world():
            for command in self.commands:
                command.apply(self.adapter.world)
        self.adapter.tracked_objects.append(self.tracked_object)

    def undo(self):
        with self.adapter.world.modify_world():
            for command in self.commands:
                command.undo()
        self.adapter.tracked_objects.remove(self.tracked_object)


class UpdateObjectDiff:
    def __init__(self, adapter: 'SemanticWorldAdapter', old_object: TrackedObject, new_object: Object):
        self.adapter = adapter
        self.old_object = old_object
        self.new_object = new_object
        self.tracked_object = self.adapter.object_to_tracked_object(new_object)

        self.commands = list()

        # Assume a single simple body as collision for perceived, dynamic objects
        if len(self.old_object.body.collision) == 0 and len(self.tracked_object.body.collision) == 1:
            # Add the collision
            self.commands.append(
                AddCollisionCommand(self.adapter, self.old_object.body, self.tracked_object.body.collision[0]))
        elif len(self.old_object.body.collision) == 1 and len(self.tracked_object.body.collision) == 0:
            # Remove the collision
            self.commands.append(
                RemoveCollisionCommand(self.adapter, self.old_object.body, self.old_object.body.collision[0]))
        elif len(self.old_object.body.collision) == 1 and len(self.tracked_object.body.collision) == 1:
            # Update the collision
            self.commands.append(
                UpdateCollisionCommand(self.adapter, self.old_object.body.collision[0],
                                       self.tracked_object.body.collision[0]))

    def apply(self):
        for command in self.commands:
            command.apply(self.adapter.world)

    def undo(self):
        for command in self.commands:
            command.undo()


class RemoveObjectDiff:
    def __init__(self, adapter: 'SemanticWorldAdapter', old_object: TrackedObject):
        self.adapter = adapter
        self.old_object = old_object

        self.commands = list()

        self.commands.append(RemoveBodyCommand(adapter, old_object.body, old_object.conns))

        for view in self.old_object.views:
            self.commands.append(RemoveViewCommand(adapter, view))

    def apply(self):
        for command in self.commands:
            command.apply(self.adapter.world)
        self.adapter.tracked_objects.remove(self.old_object)

    def undo(self):
        for command in self.commands:
            command.undo()
        self.adapter.tracked_objects.append(self.old_object)


class SemanticWorldAdapter:
    """Class to convert RoboKudo concepts to the SemanticWorld."""

    def __init__(self, cas):
        self.world = World()  # Adapter holds the main world instance
        self.root = Body(name=PrefixedName(name='root', prefix='world'))  # Use Prefix "RoboKudo"?
        self.cas = cas

        with self.world.modify_world():
            self.world.add_kinematic_structure_entity(self.root)

        self.tracked_objects: list[TrackedObject] = list()

        self.comparators = {
            "translation_vector": TranslationComparator(weight=0.4, max_distance=0.5),
            "class": ClassnameComparator(weight=0.4),
            "bbox": BboxComparator(weight=0.2),
            "color_histogram": HistogramComparator(weight=0.3),
            "semantic_color": SemanticColorComparator(weight=0.2),
            "roi": RoiComparator(weight=0)
        }

        self.class_names_to_view = {
            "Cup": Cup,
            "Milk": Milk,
            "Bueno": Bueno,
            "Salt": Salt,
            "Cornflakes": Cornflakes,
        }

        self.semantic_color_to_rgb = {
            "red": Color(R=1.0, G=0.0, B=0.0, A=1.0),
            "yellow": Color(R=1.0, G=1.0, B=0.0, A=1.0),
            "green": Color(R=0.0, G=1.0, B=0.0, A=1.0),
            "cyan": Color(R=0.0, G=1.0, B=1.0, A=1.0),
            "blue": Color(R=0.0, G=0.0, B=1.0, A=1.0),
            "magenta": Color(R=1.0, G=0.0, B=1.0, A=1.0),
            "white": Color(R=1.0, G=1.0, B=1.0, A=1.0),
            "black": Color(R=0.2, G=0.2, B=0.2, A=1.0),
            "grey": Color(R=0.5, G=0.5, B=0.5, A=1.0)
        }

    def compute_diffs(self, new_objects: list[Object]) -> list:
        diffs = []
        matched_objects: set[uuid.UUID] = set()  # old objects that were already matched to a new object
        for new_object in new_objects:
            # Skip objects without YOLO classification
            if "class" not in new_object.data:
                continue
            best_matching_object = None
            best_matching_confidence = -float("inf")

            for old_object in self.tracked_objects:
                if old_object.uid in matched_objects:
                    continue

                conf = self.compute_obj_diff(old_object.obj, new_object)
                if conf > best_matching_confidence:
                    best_matching_object = old_object
                    best_matching_confidence = conf

            if best_matching_object is not None and best_matching_confidence > 0.0:
                diffs.append(
                    UpdateObjectDiff(self, best_matching_object, new_object)
                )

                matched_objects.add(best_matching_object.uid)
            else:
                diffs.append(
                    AddObjectDiff(self, new_object)
                )

        # for obj in self.tracked_objects:
        #     if obj.uid not in matched_objects:
        #         diffs.append(RemoveObjectDiff(self, obj))
        return diffs

    def compute_obj_diff(self, old_object: Object, new_object: Object) -> float:
        old_data, new_data = old_object.data, new_object.data
        old_keys, new_keys = set(old_data.keys()), set(new_data.keys())
        comparable_data = new_keys & old_keys
        if len(comparable_data) == 0:
            return 0.0

        total_similarity = 0
        total_weight = 0

        for key in comparable_data:
            comparator = self.comparators.get(key, AdditionalDataComparator(1.0))
            similarity = comparator.compute_similarity(old_data[key], new_data[key])

            total_similarity += comparator.weight * similarity
            total_weight += comparator.weight

        confidence = total_similarity / total_weight
        return confidence

    def object_to_tracked_object(self, obj: Object) -> TrackedObject:
        """Creates a TrackedObject from a RoboKudo object."""
        body = Body()

        views = list()

        if "semantic_color" in obj.data:
            color = self.semantic_color_to_rgb[obj.data["semantic_color"].color]
        else:
            color = Color(R=0.5, G=0.5, B=0.5, A=0.5)

        if "bbox" in obj.data:
            bb: BoundingBox3DAnnotation = obj.data["bbox"]

            map_pose = transform_pose_from_cam_to_world(self.cas(), bb.pose)

            translation = map_pose.translation
            rotation = map_pose.rotation

            origin = TransformationMatrix.from_xyz_quaternion(
                pos_x=translation[0],
                pos_y=translation[1],
                pos_z=translation[2],
                quat_x=rotation[0],
                quat_y=rotation[1],
                quat_z=rotation[2],
                quat_w=rotation[3],
            )

            scale = Scale(
                x=bb.x_length,
                y=bb.y_length,
                z=bb.z_length
            )

            body.collision.append(
                Box(
                    color=color,
                    origin=origin,
                    scale=scale
                )
            )

        if "class" in obj.data:
            view = self.class_to_view(obj.data["class"].classname)
            views.append(view)

        return TrackedObject(
            obj=obj,
            body=body,
            views=views,
            conns=[],
        )

    def class_to_view(self, class_name: str) -> View:
        """Convert a classification name to a SemanticWorld View."""
        return self.class_names_to_view[class_name]()

    def apply_diffs(self, diffs: list):
        for diff in diffs:
            diff.apply()  # TODO: Maybe pass self here instead of the constructor?
