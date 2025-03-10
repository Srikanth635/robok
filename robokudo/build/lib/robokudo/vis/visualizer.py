import logging

import py_trees

from robokudo.annotators.core import BaseAnnotator
import robokudo.pipeline


class Visualizer(object):
    # Observer pattern from https://en.wikipedia.org/wiki/Observer_pattern
    class Observable:
        def __init__(self):
            self._observers = []

        def register_observer(self, observer):
            self._observers.append(observer)

        def notify_observers(self, *args, **kwargs):
            for obs in self._observers:
                obs.notify(self, *args, **kwargs)

    class Observer:
        def notify(self, observable, *args, **kwargs):
            print("Got", args, kwargs, "From", observable)
            # Show the passed data, but terminate. Make this an ABC in the future.
            raise Exception("You need to implement the notify method in your Visualizer to catch update requests.")

    class SharedState(Observable):
        """
        A SharedState for single-view annotators.
        They can switch between all Annotators to visualize a single 'active' Annotator.

        An Observer pattern is used to notify Visualizers that the to-be-shown content has to be updated due to
        processed inputs. It is NOT used for new data.
        """

        def __init__(self):
            super().__init__()
            self.active_annotator = None
            self.active_annotator_i = 0

    instances = []

    def __init__(self, pipeline: robokudo.pipeline.Pipeline, shared_visualizer_state=None):
        """Do not use this CTOR.
        Please use Visualizer.new_visualizer_instance() on the Visualizer subclass to register properly
        into the list of active Visualizers."""

        self.pipeline = pipeline
        self.indicate_termination_var = False
        self.shared_visualizer_state = shared_visualizer_state
        self.update_output = True  # Indicate that the output of this Visualizer needs to be renewed/redrawn
        self.new_data = False

        # for now we assume that every annotator outputs an image
        if self.shared_visualizer_state and not self.shared_visualizer_state.active_annotator:
            self.shared_visualizer_state.active_annotator = self.pipeline.get_annotators()[0]
            self.shared_visualizer_state.active_annotator_i = 0

        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

    def pre_tick(self):
        pass

    def tick(self):
        """The main method of each Visualizer. It is responsible for creating the necessary outputs that
        the Visualizer should show."""
        pass

    def post_tick(self):
        pass

    @staticmethod
    def static_post_tick():
        """This method is intended to be only called once per Visualizer Type, independent of the amount of same-typed Visualizers"""
        pass

    @classmethod
    def new_visualizer_instance(cls, pipeline: robokudo.pipeline.Pipeline, shared_visualizer_state=None):
        vis = cls(pipeline=pipeline, shared_visualizer_state=shared_visualizer_state)
        Visualizer.instances.append(vis)
        return vis

    @staticmethod
    def clear_visualizer_instances():
        Visualizer.instances.clear()

    def insert_input(self):
        pass

    def activate_update_output(self):
        self.update_output = True
        pass

    def new_data_available(self):
        """The caller tells this Visualizer, that new data is available for retrieval."""
        self.new_data = True

    def indicate_termination(self):
        """
        This indicates the caller if this Visualizer thinks the program execution should be terminated.
        """
        return self.indicate_termination_var

    @staticmethod
    def get_unique_types_of_visualizer_instances():
        return set([type(x) for x in Visualizer.instances])

    def update_output_flag_for_new_data(self) -> None:
        """If this Visualizer gets new data, set the update flag for rendering purposes accordingly."""
        if self.new_data:
            self.update_output = True
            self.new_data = False

    def get_visualized_annotator_outputs_for_pipeline(self) -> robokudo.annotators.outputs.AnnotatorOutputs:
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        return annotator_outputs
