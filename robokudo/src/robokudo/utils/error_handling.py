"""Error handling utilities for RoboKudo.

This module provides error handling utilities for behavior trees.

:module: error_handling
:synopsis: Error handling utilities for behavior trees
:moduleauthor: RoboKudo Team

:Dependencies:
    * py_trees
    * robokudo.identifier
    * functools.wraps
    * traceback
"""

# import logging

import py_trees
from py_trees import Blackboard

import robokudo.annotators.core
from robokudo.identifier import BBIdentifier
from functools import wraps
import traceback

# rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)


def raise_to_blackboard(exception):
    """Store exception in blackboard.

    :param exception: Exception to store or None to clear
    :type exception: Exception or None

    :Example:

    .. code-block:: python

        try:
            # Some code that might raise
            pass
        except Exception as e:
            raise_to_blackboard(e)
    """
    Blackboard().set(BBIdentifier.BLACKBOARD_EXCEPTION_NAME, exception)


def has_blackboard_exception():
    """Check if blackboard contains an exception.

    :return: True if exception exists and is not None
    :rtype: bool

    :Example:

    .. code-block:: python

        if has_blackboard_exception():
            # Handle exception
            pass
    """
    return hasattr(Blackboard(), BBIdentifier.BLACKBOARD_EXCEPTION_NAME) \
        and getattr(Blackboard(), BBIdentifier.BLACKBOARD_EXCEPTION_NAME) is not None


def get_blackboard_exception():
    """Retrieve exception from blackboard.

    :return: Stored exception or None if not found
    :rtype: Exception or None

    :Example:

    .. code-block:: python

        exc = get_blackboard_exception()
        if exc is not None:
            # Handle exception
            pass
    """
    return Blackboard().get(BBIdentifier.BLACKBOARD_EXCEPTION_NAME)


def clear_blackboard_exception():
    """Clear any stored exception from blackboard.

    :Example:

    .. code-block:: python

        clear_blackboard_exception()
        assert not has_blackboard_exception()
    """
    raise_to_blackboard(None)


def catch_and_raise_to_blackboard(function):
    """Catch and store exceptions in blackboard.

    :param function: Annotator method to wrap (update or compute)
    :type function: callable
    :return: Wrapped function that handles exceptions
    :rtype: callable

    :Example:

    .. code-block:: python

        @catch_and_raise_to_blackboard
        def update(self):
            # Method code here
            pass

    .. warning::
        Should not be used on ThreadedAnnotators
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
