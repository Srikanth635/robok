import numpy as np


# TODO Integrate
from lxml.objectify import annotate


class AnnotatorOutputStruct:
    def __init__(self):
        self.image = np.zeros((640, 480, 3), dtype="uint8")
        self.cloud = None
        self.lock = None
        self.renderNextTime = True  # render defaults on first run

class AnnotatorOutputs:
    def __init__(self):
        self.outputs = {}  # key : Annotatorname, value: {'image' = x ,'cloud' =  y, 'lock' = RLock? , 'renderNextTime' = True/False}
        self.redraw = True

    def init_annotator(self, annotator_name):
        self.outputs[annotator_name] = {
            "image": np.zeros((640, 480, 3), dtype="uint8"),
            "cloud": None,
            "lock": None,
            "renderNextTime": True  # render defaults on first run
        }

    def clear_outputs(self):
        annotator_names = [key for key in self.outputs]
        for name in annotator_names:
            self.init_annotator(name)


class AnnotatorOutputPerPipelineMap:
    def __init__(self):
        self.map = {} # Key: Pipeline Name, Value: AnnotatorOutputs