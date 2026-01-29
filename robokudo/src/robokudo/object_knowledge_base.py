"""
Object knowledge base for RoboKudo.

This module provides classes for storing and managing knowledge about objects
in RoboKudo. It includes support for object components, features, and their
spatial relationships.
"""

from dataclasses import field, dataclass
from typing import Dict, List, Any

from robokudo.defs import Region3DWithName


@dataclass
class ObjectKnowledge(Region3DWithName):
    """
    Knowledge representation for a single object.

    This class extends Region3DWithName to add support for object components
    and features. Each object can have multiple components (physical parts)
    and features (characteristics).

    :ivar components: List of component objects that make up this object
    :type components: List[Any]
    :ivar features: List of features associated with this object
    :type features: List[Any]
    """
    components: List[Any] = field(default_factory=list)
    features: List[Any] = field(default_factory=list)

    def is_frame_in_camera_coordinates(self):
        return self.frame is None or self.frame == ""


class BaseObjectKnowledgeBase:
    """
    Base class for managing object knowledge.

    This class provides functionality to store and manage knowledge about
    different objects. Each object is stored as an ObjectKnowledge instance
    and can be accessed by its name.
    """

    def __init__(self):
        """
        Initialize an empty object knowledge base.

        :ivar entries: Dictionary mapping object names to their knowledge
        :type entries: Dict[str, ObjectKnowledge]
        """
        self.entries: Dict[str, ObjectKnowledge] = dict()

    def add_entry(self, entry):
        """
        Add a single object knowledge entry.

        :param entry: The object knowledge entry to add
        :type entry: ObjectKnowledge
        :raises Exception: If the entry has no name attribute
        """
        if not hasattr(entry, "name"):
            raise Exception("Can't read name from ObjectKnowledge")

        self.entries[entry.name] = entry

    def add_entries(self, entries: list):
        """
        Add multiple object knowledge entries.

        :param entries: List of object knowledge entries to add
        :type entries: list[ObjectKnowledge]
        """
        for entry in entries:
            self.add_entry(entry)

    @staticmethod
    def has_parthood_childs(object_knowledge: ObjectKnowledge) -> bool:
        """
        Check if an object has any components or features.

        :param object_knowledge: The object knowledge to check
        :type object_knowledge: ObjectKnowledge
        :return: True if the object has components or features
        :rtype: bool
        """
        return len(object_knowledge.features) > 0 or len(object_knowledge.components) > 0
