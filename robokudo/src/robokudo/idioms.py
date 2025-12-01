"""
Module with recurring patterns of Annotators & Behaviours.
"""
import py_trees
from py_trees.behaviour import Behaviour

import robokudo.annotators.outputs
import robokudo.behaviours.action_server_checks
import robokudo.behaviours.clear_errors


def non_query_pipeline_init() -> Behaviour:
    """
    Same as pipeline_init(), but without waiting for the query-related actions to complete.
    This is the behavior which was used before Dec'25 in RK by default.
    :return:
    """
    seq = py_trees.composites.Sequence(name="Initialization Sequence", memory=True)
    seq.add_children([
        robokudo.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo.behaviours.clear_errors.ClearErrors()])

    return seq


def pipeline_init() -> Behaviour:
    """
    This method returns a Behaviour/Composite node which hosts different nodes to reset and prepare internal
    datastructures properly before the next iteration can start.
    It will reset the visualization outputs (Annotator Outputs), waits until all pending operations
    on the query server (if present) are done (abort goal operations, send goal results, etc.).
    Finally, it will clear any previous exceptions present in the error variable.
    """
    seq = py_trees.composites.Sequence(name="Initialization Sequence", memory=True)
    seq.add_children([
        robokudo.annotators.outputs.ClearAnnotatorOutputs(),
        robokudo.behaviours.action_server_checks.ActionServerPresentAndDone(),
        robokudo.behaviours.clear_errors.ClearErrors()])

    return seq
