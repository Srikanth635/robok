"""
This module contains Python decorators that can be used to easily extend the functionality
of your Annotators.
"""
import timeit
from collections import defaultdict

import robokudo.annotators.core


def timer_decorator(func):
    """Decorator that logs the execution time of a function.
    In case rk_logger is available, the execution time is logged to the logger,
    otherwise it is printed to the console.
    """

    def wrapper(*args, **kwargs):
        logger = None
        class_name = None

        if args and hasattr(args[0], "rk_logger"):
            logger = args[0].rk_logger
            class_name = args[0].__class__
        elif "self" in kwargs and hasattr(kwargs["self"], "rk_logger"):
            logger = kwargs["self"].rk_logger
            class_name = kwargs["self"].__class__

        start_time = timeit.default_timer()
        result = func(*args, **kwargs)
        end_time = timeit.default_timer()
        processing_time = end_time - start_time

        if class_name:
            log_msg = f"Function '{class_name}.{func.__name__}' took {processing_time:.3f} seconds to execute."
        else:
            log_msg = f"Function '{func.__name__}' took {processing_time:.3f} seconds to execute."

        if logger:
            logger.info(log_msg)
        else:
            print(log_msg)

        return result

    return wrapper


def record_time(func):
    """Decorator that logs the execution time of a function.
    Assumes to be only called on a member function of an Annotator.
    """
    function_name = func.__name__

    def wrapper(*args, **kwargs):
        self = args[0]
        if not hasattr(self, '__times'):
            setattr(self, '__times', defaultdict(list))
        start_time = timeit.default_timer()
        result = func(*args, **kwargs)
        end_time = timeit.default_timer()
        processing_time = end_time - start_time
        # self.__times[function_name].append(processing_time)
        self.__times[function_name] = processing_time
        return result

    return wrapper


def publish_variables(func):
    """Decorator which is used to publish all collected variable outputs with the standard mechanism"""

    def wrapper(*args, **kwargs):
        result = func(*args, **kwargs)
        assert (isinstance(args[0], robokudo.annotators.core.BaseAnnotator))
        args[0].publish_variables()
        return result

    return wrapper
