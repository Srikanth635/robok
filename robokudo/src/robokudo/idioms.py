"""
Common behavior patterns for RoboKudo pipelines.

This module provides reusable behavior patterns that are commonly used in
RoboKudo pipelines. These patterns encapsulate standard combinations of
annotators and behaviors that are frequently needed together.

The module provides:

* Standard initialization sequences for pipelines
* Common error handling patterns
* Reusable behavior combinations
"""
import py_trees

import robokudo.behaviours.clear_errors
import robokudo.annotators.outputs


def pipeline_init() -> py_trees.Behaviour:
    """
    Create a standard initialization sequence for pipelines.

    Creates a sequence behavior that performs common initialization tasks:
    
    * Clears any existing annotator outputs
    * Resets error states
    
    :return: A sequence behavior containing initialization steps
    :rtype: :class:`py_trees.Behaviour`
    """
    seq = py_trees.Sequence("Init")
    seq.add_children([
        robokudo.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo.behaviours.clear_errors.ClearErrors()])

    return seq
