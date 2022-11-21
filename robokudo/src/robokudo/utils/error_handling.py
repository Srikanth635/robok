import py_trees
from py_trees import Blackboard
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
    @wraps(function)
    def wrapper(*args, **kwargs):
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
