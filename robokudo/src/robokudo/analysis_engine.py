from typing import Protocol
from py_trees.behaviour import Behaviour
import py_trees


class AnalysisEngineInterface(Protocol):
    """
    Interface for Analysis Engines to implement. This will be loaded by the RK runner.
    Please do NOT instantiate this class directly. 
    The idea is to define a subclass of this interface which is providing an implementation of your desired behaviour tree.
    See src/robokudo/descriptors/analysis_engines for examples.
    """

    def name(self) -> str:
        return None

    def implementation(self) -> Behaviour:
        return None
