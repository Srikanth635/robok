import logging

import open3d as o3d  # this import creates a SIGINT during unit test execution....

from robokudo.annotators.core import BaseAnnotator
import robokudo.defs
from robokudo.vis.visualizer import Visualizer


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
            self.viewer3d = Viewer3D(self.window_title() + "_3D")

        annotator_outputs = self.get_visualized_annotator_outputs_for_pipeline()

        active_annotator_instance = self.shared_visualizer_state.active_annotator  # type: BaseAnnotator

        self.update_output_flag_for_new_data()

        if self.update_output:
            self.update_output = False

            geometries = None
            # We might not yet have visual output set up for this annotator
            # This might happen in dynamic perception pipelines, where annotators have not been set up
            # during construction of the tree AND don't generate cloud outputs.
            # => Fetch geometry if present
            if active_annotator_instance.name in annotator_outputs.outputs:
                geometries = annotator_outputs.outputs[active_annotator_instance.name].geometries

            self.viewer3d.update_cloud(geometries)

        tick_result = self.viewer3d.tick()  # right now, this is the last update call. if that's true, the GUI is happy.

        if not tick_result:
            self.indicate_termination_var = True

    # TODO Refactor with CVVisualizer
    def window_title(self):
        window_name = "RoboKudo/" + self.pipeline.name
        return window_name


class Viewer3D(object):
    def __init__(self, title):
        self.first_cloud = True
        self.CLOUD_NAME = 'Viewer3D'
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
        app = o3d.visualization.gui.Application.instance
        app.initialize()

        self.rk_logger.info("Starting O3DVisualizer. 3D output might be broken if no success message follows. "
                            "Try rebooting the machine if running local or check GPU passthrough in Docker.")
        self.main_vis = o3d.visualization.O3DVisualizer(title)
        self.rk_logger.info("Starting O3DVisualizer was successful")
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
