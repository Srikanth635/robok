import cv2
import numpy
import rospy
import sensor_msgs

from cv_bridge import CvBridge
from robokudo.annotators.core import BaseAnnotator
import robokudo.defs
from robokudo.vis.visualizer import Visualizer


class SharedROSVisualizer(Visualizer, Visualizer.Observer):
    """A single-view ROS Image Publisher. It publishes the active annotator from the SharedState."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # This Visualizer works with a shared state and needs notifications
        self.shared_visualizer_state.register_observer(self)
        self.ros_image_publisher = rospy.Publisher(f"~{self.pipeline.name}/output_image",
                                                   sensor_msgs.msg.Image, queue_size=10)
        self.ros_image_cv_bridge = CvBridge()

    def tick(self):
        annotator_outputs = self.get_visualized_annotator_outputs_for_pipeline()

        assert (self.shared_visualizer_state.active_annotator is not None)
        # active_annotator_instance = self.active_annotator  # type: BaseAnnotator
        active_annotator_instance: BaseAnnotator = self.shared_visualizer_state.active_annotator

        self.update_output_flag_for_new_data()

        # Check if we have to render something
        if self.update_output:
            self.update_output = False
            # 2D imshow output
            img = None
            if active_annotator_instance.name not in annotator_outputs.outputs:
                # We do not yet have visual output set up for this annotator
                # This might happen in dynamic perception pipelines, where annotators have not been set up
                # during construction of the tree AND don't generate image outputs.
                # Create an empty image to show in the visualizer
                img = numpy.zeros((640, 480, 3), dtype="uint8")
            else:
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
                    f"~{self.pipeline.name}/{annotator.name}/output_image",
                    sensor_msgs.msg.Image, queue_size=10)

        # TODO Remove publishers of non-existing annotators? Might not be worth the cost of re-instantiation is
        # often necessary due to changing annotator lists

    def tick(self):
        annotator_outputs = self.get_visualized_annotator_outputs_for_pipeline()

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
