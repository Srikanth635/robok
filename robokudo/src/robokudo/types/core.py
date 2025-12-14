# The 'object' of Robokudo types. Comparable to uima.cas.TOP in uimacpp
class Type:
    def __init__(self):
        pass


class Identifiable(Type):
    def __init__(self):
        super().__init__()
        self.id = str("")


class Nameable(Type):
    def __init__(self):
        super().__init__()
        self.name = str("")


class Query(Type):
    def __init__(self):
        super().__init__()
        self.query = str("")


# class Scene(Identifiable):
#     def __init__(self):
#         super(Scene, self).__init__()
#         self.timestamp = 0
#         self.viewpoint = None  # type: BaseAnnotator #TODO TF time stamped
#

class Annotation(Type):
    def __init__(self):
        super().__init__()
        self.source = str("")


class IdentifiableAnnotation(Annotation, Identifiable):
    def __init__(self):
        super().__init__()
