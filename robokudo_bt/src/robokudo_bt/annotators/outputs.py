import numpy as np


# TODO Integrate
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


class AnnotatorOutputPerPipelineMap:
    def __init__(self):
        self.map = {} # Key: Pipeline Name, Value: AnnotatorOutputs