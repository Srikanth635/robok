"""
Module with recurring patterns of Annotators & Behaviours.
"""
import py_trees
from py_trees.behaviour import Behaviour

import robokudo.behaviours.clear_errors
import robokudo.annotators.outputs


def pipeline_init() -> Behaviour:
    seq = py_trees.composites.Sequence(name="Initialization Sequence", memory=True)
    seq.add_children([
        robokudo.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo.behaviours.clear_errors.ClearErrors()])

    return seq


