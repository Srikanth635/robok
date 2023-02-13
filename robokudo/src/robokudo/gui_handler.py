import cv2
import open3d as o3d

import py_trees
import rospy
import sensor_msgs

import robokudo.pipeline
import robokudo.annotators.outputs
from robokudo.annotators.core import BaseAnnotator

from cv_bridge import CvBridge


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


class GUIHandler(object):
    """
    A class handling the actual GUI rendering for a given pipeline.
    Will also take care of the callback handling.
    """

    def __init__(self, pipeline: robokudo.pipeline.Pipeline):
        self.pipeline = pipeline
        self.viewer3d = None

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")

        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        # for now we assume that every annotator outputs an image
        self.active_annotator = self.pipeline.get_annotators()[0]
        self.active_annotator_i = 0
        # This variable will cause the update only to happen when the PipelineGUI has notified us
        # This should ensure, that images are primarily update when the pipeline is completed.
        self.update_image_next_time = True

        self.ros_image_publisher = rospy.Publisher(f"/{robokudo.defs.NAME}/{self.pipeline.name}/output_image", sensor_msgs.msg.Image, queue_size=10)
        self.ros_image_cv_bridge = CvBridge()


    def mouse_callback_cv(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDBLCLK:
            print(f"CV image clicked at {x}x{y}")

    def handle(self):
        if self.viewer3d is None:
            # self.viewer3d = Viewer3D()
            self.viewer3d = Viewer3D(self.window_title() + "_3D")

        assert (self.active_annotator is not None)
        # active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        active_annotator_instance: BaseAnnotator = self.active_annotator

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_visualized = blackboard.get("annotator_output_pipeline_map_visualized")
        annotator_outputs = annotator_output_pipeline_map_visualized.map[self.pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))

        if annotator_outputs.redraw:
            annotator_outputs.redraw = False
            self.update_image_next_time = True

        # Check if we have to render something
        if self.update_image_next_time:
            self.update_image_next_time = False
            if annotator_outputs.outputs[active_annotator_instance.name].render_next_time:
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
                cv2.setMouseCallback(window_title, GUIHandler.mouse_callback_cv)
                cv2.imshow(window_title, img_with_annotator_text)

                # 2D ROS output
                self.ros_image_publisher.publish(self.ros_image_cv_bridge.cv2_to_imgmsg(img_with_annotator_text))

                # 3D output
                geometries = annotator_outputs.outputs[active_annotator_instance.name].geometries
                self.viewer3d.update_cloud(geometries)


        # The 3d viewer has to tick each time to handle all the GUI interactions.
        return self.viewer3d.tick() # right now, this is the last update call. if that's true, the GUI is happy.
        # return True

    def window_title(self):
        window_name = "RoboKudo/" + self.pipeline.name
        return window_name

    def handle_keycallback(self, key):
        """
        Handle a key-presses that happened in the corresponding GUI of this GUIHandler.

        :param key: An ASCII char
        :return: false if GUI reports abort (right now this only happens when ESC is pressed)
        """
        active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        annotator_list = self.pipeline.get_annotators()

        if key == 27:  # ESC
            return False

        if key == 81 or key == 112:
            self.active_annotator_i = len(annotator_list) - 1 \
                if self.active_annotator_i == 0 else self.active_annotator_i - 1

            # If the available annotators are changing dynamically, we have to ensure
            # that we still point to a valid annotator.
            # Naive approach: Just use the last one in the list
            if self.active_annotator_i < len(annotator_list):
                self.active_annotator = annotator_list[self.active_annotator_i]
            else:
                self.active_annotator_i = len(annotator_list) -1
            self.update_image_next_time = True
            return True

        if key == 83 or key == 110:  # right arrow
            self.active_annotator_i = 0 \
                if self.active_annotator_i == len(annotator_list) - 1 else self.active_annotator_i + 1
            self.active_annotator = annotator_list[self.active_annotator_i]
            self.update_image_next_time = True
            return True

        if key == 32:  # space
            blackboard = py_trees.blackboard.Blackboard()
            blackboard.set("pipeline_trigger", True)

        # all other keys can be handled by the annotator
        active_annotator_instance.key_callback(key)
        return True
