import py_trees
from py_trees import Blackboard

import robokudo.annotators.core
from robokudo.identifier import BBIdentifier
from functools import wraps
import traceback


def raise_to_blackboard(exception):
    Blackboard().set(BBIdentifier.BLACKBOARD_EXCEPTION_NAME, exception)


def has_blackboard_exception():
    return hasattr(Blackboard(), BBIdentifier.BLACKBOARD_EXCEPTION_NAME) \
           and getattr(Blackboard(), BBIdentifier.BLACKBOARD_EXCEPTION_NAME) is not None


def get_blackboard_exception():
    return Blackboard().get(BBIdentifier.BLACKBOARD_EXCEPTION_NAME)


def clear_blackboard_exception():
    raise_to_blackboard(None)


def catch_and_raise_to_blackboard(function):
    """
    This decorator is used to catch exceptions in Annotators to place them into the blackboard. Mostly useful in
    analysis-engines that have a query-interface which should return a failure back to the action-server caller
    if one of the Annotators yields an exception.

    Please note, that ThreadedAnnotators need a different decorator.
    Use threaded_catch_and_raise_to_blackboard instead!

    :param function: The update method of the desired Behaviour
    :return: py_trees.Status.FAILURE , if an exception has been catched or found in the Blackboard.
    """
    @wraps(function)
    def wrapper(*args, **kwargs):
        # This wrapper should NOT be used on ThreadedAnnotators!  See docstring.
        # assert (not (isinstance(args[0], robokudo.annotators.core.ThreadedAnnotator)))
        if has_blackboard_exception():
            return py_trees.Status.FAILURE
        try:
            r = function(*args, **kwargs)
        except Exception as e:
            traceback.print_exc()
            raise_to_blackboard(e)
            return py_trees.Status.FAILURE
        return r

    return wrapper


def threaded_catch_and_raise_to_blackboard(function):
    """
    This decorator achieves a similar functionality to catch_and_raise_to_blackboard, but is specifically suitable
    for ThreadedAnnotator which use a different way to return Status feedback (via Queues).

    :param function:
    :return: None
    """

    @wraps(function)
    def wrapper(*args, **kwargs):
        assert (isinstance(args[0], robokudo.annotators.core.ThreadedAnnotator))
        if has_blackboard_exception():
            args[1].put(py_trees.Status.FAILURE)
            return
        try:
            r = function(*args, **kwargs)
        except Exception as e:
            traceback.print_exc()
            raise_to_blackboard(e)
            args[1].put(py_trees.Status.FAILURE)
            return
        return r

    return wrapper
