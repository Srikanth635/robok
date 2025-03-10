# import logging

import py_trees
from py_trees.blackboard import Blackboard

import robokudo.annotators.core
from robokudo.identifier import BBIdentifier
from functools import wraps
import traceback

# rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)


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

    :param function: The update or compute method of the desired Annotator
    :return: py_trees.Status.FAILURE , if an exception has been catched or found in the Blackboard.
    """

    @wraps(function)
    def wrapper(*args, **kwargs):
        # This wrapper should NOT be used on ThreadedAnnotators!  See docstring.
        # assert (not (isinstance(args[0], robokudo.annotators.core.ThreadedAnnotator)))
        if has_blackboard_exception():
            return py_trees.common.Status.FAILURE
        try:
            r = function(*args, **kwargs)
        except Exception as e:
            traceback.print_exc()
            raise_to_blackboard(e)
            return py_trees.common.Status.FAILURE
        return r

    return wrapper
