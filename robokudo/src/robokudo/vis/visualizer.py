import subprocess
import sys

import cv2
import open3d as o3d
import py_trees
import rospy
import sensor_msgs
from cv_bridge import CvBridge

import robokudo.pipeline
# from timeit import default_timer
from typing import Optional
from dataclasses import dataclass

from robokudo.annotators.core import BaseAnnotator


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
        self.pipeline = pipeline
        self.indicate_termination_var = False
        self.shared_visualizer_state = shared_visualizer_state
        self.update_output = True
        self.new_data = False

        # for now we assume that every annotator outputs an image
        if not self.shared_visualizer_state.active_annotator:
            self.shared_visualizer_state.active_annotator = self.pipeline.get_annotators()[0]
            self.shared_visualizer_state.active_annotator_i = 0

        # This variable will cause the update only to happen when the PipelineGUI has notified us
        # This should ensure, that images are primarily update when the pipeline is completed.
        # self.update_image_next_time = True # Set by parent class

    def pre_tick(self):
        pass

    def tick(self):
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


class CVVisualizer(Visualizer, Visualizer.Observer):

    def __init__(self, *args, **kwargs):
        super(CVVisualizer, self).__init__(*args, **kwargs)
        # This Visualizer works with a shared state and needs notifications
        self.shared_visualizer_state.register_observer(self)

    def tick(self):
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        assert (self.shared_visualizer_state.active_annotator is not None)
        # active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        active_annotator_instance: BaseAnnotator = self.shared_visualizer_state.active_annotator

        self.update_output_flag_for_new_data()

        # Check if we have to render something
        if self.update_output:
            self.update_output = False
            # 2D imshow output
            img = annotator_outputs.outputs[active_annotator_instance.name].image
            img_with_annotator_text = cv2.putText(img,
                                                  active_annotator_instance.name,
                                                  (15, 15),
                                                  cv2.FONT_HERSHEY_SIMPLEX,
                                                  0.5,
                                                  (0, 255, 0),
                                                  2)
            window_title = self.window_title()
            cv2.namedWindow(window_title)
            # cv2.setMouseCallback(window_title, GUIHandler.mouse_callback_cv)
            cv2.imshow(window_title, img_with_annotator_text)

    def window_title(self):
        window_name = "RoboKudo/" + self.pipeline.name
        return window_name

    def notify(self, observable, *args, **kwargs):
        self.update_output = True

    @staticmethod
    def static_post_tick():
        key = cv2.waitKey(1)

        if key == -1:  # no key pressed. return directly
            return

        cv_visualizer_for_key = CVVisualizer.get_gui_handler_for_detected_key()
        if not cv_visualizer_for_key:
            raise Exception("Couldn't map input key from CV window to a Visualizer class.")

        # Key Callback returns false when execution should be stopped.
        if not cv_visualizer_for_key.handle_keycallback(key):
            cv_visualizer_for_key.indicate_termination_var = True

    @staticmethod
    def get_gui_handler_for_detected_key():  # -> Optional[robokudo.vis.visualizer.CVVisualizer]:
        # Place a system call to get the title of the window that is currently focussed.
        get_imshow_title = \
            subprocess.run(
                "xprop -id $(xprop -root _NET_ACTIVE_WINDOW | cut -d ' ' -f 5) WM_NAME | awk -F '\"' '{print $2}'",
                capture_output=True, shell=True)
        if get_imshow_title.returncode != 0:
            print(f"GUI Handling can't call system method to get window title: {get_imshow_title.stderr}")
            sys.exit(1)

        imshow_title = get_imshow_title.stdout.strip().decode('utf-8')
        pipeline_name_of_focussed_gui = imshow_title.strip().replace('RoboKudo/', '')

        cv_visualizers = [cv for cv in Visualizer.instances if isinstance(cv, CVVisualizer)]

        for cv_visualizer in cv_visualizers:
            if cv_visualizer.pipeline.name == pipeline_name_of_focussed_gui:
                return cv_visualizer

        return None

    def handle_keycallback(self, key):
        """
        Handle a key-presses that happened in the corresponding GUI of this GUIHandler.

        :param key: An ASCII char
        :return: false if GUI reports abort (right now this only happens when ESC is pressed)
        """
        # assert(isinstance(self.shared_visualizer_state, Visualizer.SharedState))
        vis_state = self.shared_visualizer_state  # type: Visualizer.SharedState

        active_annotator_instance = vis_state.active_annotator  # type: BaseAnnotator
        annotator_list = self.pipeline.get_annotators()

        if key == 27:  # ESC
            return False

        if key == 81 or key == 112:
            vis_state.active_annotator_i = len(annotator_list) - 1 \
                if vis_state.active_annotator_i == 0 else vis_state.active_annotator_i - 1

            # If the available annotators are changing dynamically, we have to ensure
            # that we still point to a valid annotator.
            # Naive approach: Just use the last one in the list
            if vis_state.active_annotator_i < len(annotator_list):
                vis_state.active_annotator = annotator_list[vis_state.active_annotator_i]
            else:
                vis_state.active_annotator_i = len(annotator_list) - 1
            self.shared_visualizer_state.notify_observers()
            return True

        if key == 83 or key == 110:  # right arrow
            vis_state.active_annotator_i = 0 \
                if vis_state.active_annotator_i == len(annotator_list) - 1 else vis_state.active_annotator_i + 1
            vis_state.active_annotator = annotator_list[vis_state.active_annotator_i]
            self.shared_visualizer_state.notify_observers()
            return True

        if key == 32:  # space
            blackboard = py_trees.blackboard.Blackboard()
            blackboard.set("pipeline_trigger", True)

        # all other keys can be handled by the annotator
        active_annotator_instance.key_callback(key)
        return True


class O3DVisualizer(Visualizer, Visualizer.Observer):

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.viewer3d = None
        # This Visualizer works with a shared state and needs notifications
        self.shared_visualizer_state.register_observer(self)

    def notify(self, observable, *args, **kwargs):
        self.update_output = True

    def tick(self):
        if self.viewer3d is None:
            # self.viewer3d = Viewer3D()
            self.viewer3d = Viewer3D(self.window_title() + "_3D")

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        active_annotator_instance = self.shared_visualizer_state.active_annotator  # type: BaseAnnotator

        self.update_output_flag_for_new_data()

        if self.update_output:
            self.update_output = False
            geometries = annotator_outputs.outputs[active_annotator_instance.name].geometries
            self.viewer3d.update_cloud(geometries)

        tick_result = self.viewer3d.tick()  # right now, this is the last update call. if that's true, the GUI is happy.

        if not tick_result:
            self.indicate_termination_var = True

    # TODO Refactor with CVVisualizer
    def window_title(self):
        window_name = "RoboKudo/" + self.pipeline.name
        return window_name


class SharedROSVisualizer(Visualizer):
    """A single-view ROS Image Publisher. It publishes the active annotator from the SharedState."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # This Visualizer works with a shared state and needs notifications
        self.shared_visualizer_state.register_observer(self)
        self.ros_image_publisher = rospy.Publisher(f"/{robokudo.defs.NAME}/{self.pipeline.name}/output_image",
                                                   sensor_msgs.msg.Image, queue_size=10)
        self.ros_image_cv_bridge = CvBridge()

    def tick(self):
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        assert (self.shared_visualizer_state.active_annotator is not None)
        # active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        active_annotator_instance: BaseAnnotator = self.shared_visualizer_state.active_annotator

        self.update_output_flag_for_new_data()

        # Check if we have to render something
        if self.update_output:
            self.update_output = False
            # 2D imshow output
            img = annotator_outputs.outputs[active_annotator_instance.name].image
            img_with_annotator_text = cv2.putText(img,
                                                  active_annotator_instance.name,
                                                  (15, 15),
                                                  cv2.FONT_HERSHEY_SIMPLEX,
                                                  0.5,
                                                  (0, 255, 0),
                                                  2)
            self.ros_image_publisher.publish(self.ros_image_cv_bridge.cv2_to_imgmsg(img_with_annotator_text))

    def notify(self, observable, *args, **kwargs):
        self.update_output = True


class AllAnnotatorROSVisualizer(Visualizer):
    """A ROS Image Publisher that publishes the output of all images in the given Pipeline."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # This Visualizer works with a shared state and needs notifications
        self.ros_image_publishers = {}  # Dict of Publishers based on annotator name
        self.ros_image_cv_bridge = CvBridge()

    def update_ros_image_publishers(self):
        annotator_list = self.pipeline.get_annotators()
        for annotator in annotator_list:
            if annotator.name not in self.ros_image_publishers:
                self.ros_image_publishers[annotator.name] = rospy.Publisher(
                    f"/{robokudo.defs.NAME}/{self.pipeline.name}/{annotator.name}/output_image",
                    sensor_msgs.msg.Image, queue_size=10)

        # TODO Remove publishers of non-existing annotators? Might not be worth the cost if re-instantiation is
        # often necessary due to changing annotator lists

    def tick(self):
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        self.update_output_flag_for_new_data()

        # Check if we have to render something
        if self.update_output:
            self.update_output = False

            self.update_ros_image_publishers()

            for annotator_name, annotator_output in annotator_outputs.outputs.items():
                img = annotator_output.image
                self.ros_image_publishers[annotator_name].publish(self.ros_image_cv_bridge.cv2_to_imgmsg(img))

    def notify(self, observable, *args, **kwargs):
        self.update_output = True


class Viewer3D(object):
    def __init__(self, title):
        self.first_cloud = True
        self.CLOUD_NAME = 'Viewer3D'
        app = o3d.visualization.gui.Application.instance
        app.initialize()

        self.main_vis = o3d.visualization.O3DVisualizer(title)
        app.add_window(self.main_vis)

        self.visualized_geometries = []  # names of visualized geometries

    def tick(self):
        app = o3d.visualization.gui.Application.instance
        tick_return = app.run_one_tick()
        if tick_return:
            self.main_vis.post_redraw()
        return tick_return

    def update_cloud(self, geometries):
        """
        This method will update the o3d visualizer based on the outputs of the annotators.

        :param geometries: This parameter holds the geometries to be drawn. It should behave like o3d.visualization.draw,
        which means that you can either pass a drawable geometry, a dict with a drawable geometry
        (see
        https://github.com/isl-org/Open3D/blob/73bbddc8851b1670b7e74b7cf7af969360f48317/examples/python/visualization/draw.py#L123
        for an example) or a list of both.
        :return: None
        """
        if geometries is None:
            return

        # local method to add a single geometry. either based on the geometry being fully
        # defined with a dict or being a plain geometry object
        def add(g, n):
            # name = None
            if isinstance(g, dict):
                self.main_vis.add_geometry(g)
                name = g["name"]
            else:
                name = "Object " + str(n)
                self.main_vis.add_geometry(name, g)

            self.visualized_geometries.append(name)

        # Add all geometries from the given parameter.
        # It is safe to either input a plain geometry object or a list of objects.
        def add_all(geometries_to_add):
            n = 1
            if isinstance(geometries_to_add, list):
                for g in geometries_to_add:
                    add(g, n)
                    n += 1
            elif geometries_to_add is not None:
                add(geometries_to_add, n)

        if self.first_cloud:

            def add_first_cloud():
                add_all(geometries)

                self.main_vis.reset_camera_to_default()
                self.main_vis.setup_camera(60,
                                           [0, 0, 3],  # gaze coordinates
                                           [0, 0, -1.5],  # camera position
                                           [0, -1, 0])  # turn cloud in viewer? from tutorial

                coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.3)

                # The origin should always stay in the window. It will not be added to the
                # house-keeping list self.visualized_geometries
                self.main_vis.add_geometry("origin", coordinate_frame)

            add_first_cloud()
            self.first_cloud = False
        else:
            def update_with_cloud():
                for vg in self.visualized_geometries:
                    self.main_vis.remove_geometry(vg)
                self.visualized_geometries = []

                add_all(geometries)

            update_with_cloud()
