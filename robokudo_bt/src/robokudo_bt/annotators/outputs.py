import numpy as np


class AnnotatorOutputs:
    def __init__(self):
        self.outputs = {}  # key : Annotatorname, value: {'image' = x ,'cloud' =  y, 'lock' = RLock? , 'renderNextTime' = True/False}

    def init_annotator(self, annotator_name):
        self.outputs[annotator_name] = {
            "image": np.zeros((640, 480, 3), dtype="uint8"),
            "cloud": None,
            "lock": None,
            "renderNextTime": True  # render defaults on first run
        }