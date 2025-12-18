from typing import Protocol
from py_trees.behaviour import Behaviour
import py_trees


class AnalysisEngineInterface(Protocol):
    """
    Interface for Analysis Engines to implement. This will be loaded by the RK runner.
    Please do NOT instantiate this class directly. 
    The idea is to define a subclass of this interface which is providing an implementation of your desired behaviour tree.
    See src/robokudo/descriptors/analysis_engines for examples.
    The AE is always the top-level part of the executed tree. For included subparts, please checkout
    SubtreeInterface.
    """

    top_level: bool = True

    def name(self) -> str:
        return None

    def implementation(self) -> Behaviour:
        return None

class SubtreeInterface(AnalysisEngineInterface):
    """
    Analysis Engines often contain reusable components which are used across different use cases.
    To represent these parts, use the SubtreeInterface and create a subclass.
    Similarly to an AnalysisEngine, return the py_trees.Behaviour in the implementation method.

    To provide semantic difference,
    """
    top_level = False

