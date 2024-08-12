from dataclasses import field, dataclass
from typing import Dict, List, Any

from robokudo.defs import Region3DWithName


@dataclass
class ObjectKnowledge(Region3DWithName):
    components: List[Any] = field(default_factory=list)
    features: List[Any] = field(default_factory=list)


class BaseObjectKnowledgeBase:
    def __init__(self):
        self.entries: Dict[str, ObjectKnowledge] = dict()

    def add_entry(self, entry):
        if not hasattr(entry, "name"):
            raise Exception("Can't read name from ObjectKnowledge")

        self.entries[entry.name] = entry

    def add_entries(self, entries: list):
        for entry in entries:
            self.add_entry(entry)

    @staticmethod
    def has_parthood_childs(object_knowledge: ObjectKnowledge):
        return len(object_knowledge.features) > 0 or len(object_knowledge.components) > 0
