"""
This module contains methods that allow you to quickly check if a certain condition is met in the CAS.
Returns SUCCESS if true, FAILURE otherwise.
Never returns RUNNING. For RUNNING, check CASCondition / cas_condition.py
"""
import functools
from typing import Callable

import py_trees

import robokudo.annotators.core
import robokudo.cas
import robokudo.types


class CASCheckFunc(robokudo.annotators.core.BaseAnnotator):
    """
    Check if the return value of a given function is TRUE. Return SUCCESS in this case.
    The func gets access to the CAS.
    """

    def __init__(self, name="CASCheckFunc", func: Callable[[robokudo.cas.CAS], bool] = None, raise_with_str: str = ""):
        """

        :param name: The name of this node in the BT
        :param func: A function that looks into the cas and checks if a certain condition is met.
                     True makes this Behavior return SUCCESS when ticked.
        :param raise_with_str: If this is set to a non-empty script,
               the method will raise an Exception and return FAILURE.
               This is useful, if your condition should terminate a query-execution and inform the caller about it.
        """
        super(CASCheckFunc, self).__init__(name=name)
        if func is None:
            raise Exception("CASCheckFunc needs a function to work properly. Please pass 'func'.")
        self.func = func
        self.raise_with_str = raise_with_str

    def update(self):
        cas = self.get_cas()
        if self.func(cas):
            return py_trees.common.Status.SUCCESS
        else:
            if self.raise_with_str != "":
                raise Exception(self.raise_with_str)
            else:
                return py_trees.common.Status.FAILURE


def any_of_type_present(annotation_type, cas: robokudo.cas.CAS):
    annotations = cas.filter_annotations_by_type(annotation_type)
    return len(annotations) > 0


class CASCheckAnnotationTypeExists(CASCheckFunc):
    """
    Return SUCCESS, if an Annotation of a specific RoboKudo Type exists in the CAS.
    """

    def __init__(self, name="CASCheckAnnotationTypeExists", annotation_type=None, raise_with_str: str = ""):
        func = functools.partial(any_of_type_present, annotation_type)
        super(CASCheckAnnotationTypeExists, self).__init__(name=name, func=func, raise_with_str=raise_with_str)


class CASCheckOHExists(CASCheckAnnotationTypeExists):
    """
    Return SUCCESS, if ObjectHypotheses are in the CAS.
    """

    def __init__(self, name="CASCheckOHExists", raise_with_str: str = ""):
        super(CASCheckOHExists, self).__init__(name=name,
                                               annotation_type=robokudo.types.scene.ObjectHypothesis,
                                               raise_with_str=raise_with_str)
