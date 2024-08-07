from dataclasses import dataclass, field
from typing import List, Any

from robokudo.defs import Region3DWithName


@dataclass
class ObjectKnowledge(Region3DWithName):
    components: List[Any] = field(default_factory=list)
    features: List[Any] = field(default_factory=list)



