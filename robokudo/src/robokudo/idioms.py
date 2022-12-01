"""
Module with recurring patterns of Annotators & Behaviours.
"""
import py_trees

import robokudo.behaviours.clear_errors
import robokudo.annotators.outputs


def pipeline_init() -> py_trees.Behaviour:
    seq = py_trees.Sequence("Init")
    seq.add_children([
        robokudo.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo.behaviours.clear_errors.ClearErrors()])

    return seq
