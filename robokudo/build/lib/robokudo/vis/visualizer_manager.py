import copy
import logging
import subprocess
import sys
from timeit import default_timer
from typing import Optional

import cv2
import py_trees

import robokudo.pipeline
import robokudo.vis.visualizer
import robokudo.vis.cv_visualizer
import robokudo.vis.o3d_visualizer
import robokudo.vis.ros_visualizer
import robokudo.defs
from py_trees.behaviour import Behaviour

class VisualizationManager(Behaviour):

    def __init__(self, name):
        super().__init__(name=name)
        self.pipelines = {}
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
        self.visualizer_types = [
            robokudo.vis.cv_visualizer.CVVisualizer,
            robokudo.vis.o3d_visualizer.O3DVisualizer,
            robokudo.vis.ros_visualizer.SharedROSVisualizer,
            robokudo.vis.ros_visualizer.AllAnnotatorROSVisualizer,
        ]
        self.visualizers = {}  # key pipeline name to list of Visualizers

    def create_visualizers_for_pipeline(self, pipeline: robokudo.pipeline.Pipeline):
        # TODO Handle shared visualization context - Not all Visualizers need one!
        shared_state = robokudo.vis.visualizer.Visualizer.SharedState()
        visualizers = [visclass.new_visualizer_instance(pipeline=pipeline, shared_visualizer_state=shared_state) for
                       visclass in
                       self.visualizer_types]
        self.visualizers[pipeline.name] = visualizers

    @staticmethod
    def visualizer_instances():
        return robokudo.vis.visualizer.Visualizer.instances

    def initialise(self):
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)
        self.pipelines = {}
        # The GUIManager should live one level below the top-node (Parallel)
        # Initially fill a list of all Pipelines
        for node in self.parent.iterate():
            if isinstance(node, robokudo.pipeline.Pipeline):
                self.pipelines[node.name] = node

    def update(self):
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)
        start_timer = default_timer()

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")  # Working buffer
        annotator_output_pipeline_map_visualized = blackboard.get(
            "annotator_output_pipeline_map_visualized")  # Vis only

        # Create Visualized Buffer if new data is available
        for pipeline_name in annotator_output_pipeline_map_buffer.map:
            if annotator_output_pipeline_map_buffer.map[pipeline_name].redraw:
                self.rk_logger.debug("%s.update(): Redraw flag on Pipeline %s is true. Copying data"
                                     % (self.__class__.__name__, pipeline_name))

                annotator_output_pipeline_map_visualized.map[pipeline_name] = \
                    copy.deepcopy(annotator_output_pipeline_map_buffer.map[pipeline_name])

                annotator_output_pipeline_map_buffer.map[pipeline_name].redraw = False

        # Create new Visualizers based on the visualization data
        for pipeline_name in annotator_output_pipeline_map_visualized.map:
            assert (pipeline_name in self.pipelines)

            if pipeline_name not in self.visualizers:
                self.create_visualizers_for_pipeline(self.pipelines[pipeline_name])

            # TODO Maybe this should be another variable!
            # Ping Visualizers if there is new data for this Pipeline
            if annotator_output_pipeline_map_visualized.map[pipeline_name].redraw:
                for visualizer in self.visualizers[pipeline_name]:
                    visualizer.new_data_available()

                # Visualizers have been informed
                annotator_output_pipeline_map_visualized.map[pipeline_name].redraw = False

        # Pre-tick
        for pipeline_name, visualizer_list in self.visualizers.items():
            for visualizer in visualizer_list:
                visualizer.pre_tick()

        # Tick
        for pipeline_name, visualizer_list in self.visualizers.items():
            for visualizer in visualizer_list:
                visualizer.tick()
        # Post Tick
        for pipeline_name, visualizer_list in self.visualizers.items():
            for visualizer in visualizer_list:
                visualizer.post_tick()

        # Static Post Tick
        for visualizer_type in self.visualizer_types:
            visualizer_type.static_post_tick()

        # Check if one Visualizer returned a termination signal
        for vis in VisualizationManager.visualizer_instances():
            if vis.indicate_termination():
                return py_trees.common.Status.FAILURE

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'

        return py_trees.common.Status.RUNNING
