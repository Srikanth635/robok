"""
This module contains Python decorators that can be used to easily extend the functionality
of your Annotators.
"""
import timeit


def timer_decorator(func):
    """Decorator that prints the execution time of a function."""

    def wrapper(*args, **kwargs):
        start_time = timeit.default_timer()
        result = func(*args, **kwargs)
        end_time = timeit.default_timer()
        processing_time = end_time - start_time
        print(f"Function '{func.__name__}' took {processing_time:.3f} seconds to execute.")
        return result

    return wrapper
