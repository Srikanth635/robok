from typing import Protocol


class AnalysisEngineInterface(Protocol):
    """
    Interface for Analysis Engines to implement. This will be loaded by the RK runner.
    """

    def name(self):
        return None

    def implementation(self):
        return None
