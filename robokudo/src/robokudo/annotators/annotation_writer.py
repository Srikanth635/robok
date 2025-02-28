import copy
from timeit import default_timer
import py_trees
import robokudo.io.storage

import os
import shutil

import rospy
import std_msgs

import robokudo.utils.serialization as serializer


class AnnotationStorageWriter(robokudo.annotators.core.BaseAnnotator):
    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.basic_path = "annotations"
                self.suffix = "json"

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="AnnotationStorageWriter", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

        self.counter = -1

    def update(self):
        start_timer = default_timer()

        # encode data as json string
        json_data_string = serializer.encode(self.get_cas().annotations)

        dir_path = os.path.join(self.descriptor.parameters.basic_path, self.name)

        # increase count
        self.counter += 1

        if self.counter == 0 and os.path.exists(dir_path):
            shutil.rmtree(dir_path)

        os.makedirs(dir_path, exist_ok=True)

        json_path = os.path.join(dir_path, "{}.{}".format(self.counter, self.descriptor.parameters.suffix))
        with open(json_path, "w") as f:
            f.write(json_data_string)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS


class AnnotationPublisherWriter(robokudo.annotators.core.BaseAnnotator):
    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.topic_name = "/annotations"

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="AnnotationPublisherWriter", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

        self.pub = None

    def setup(self, timeout):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)

        self.pub = rospy.Publisher(self.descriptor.parameters.topic_name,
                                   std_msgs.msg.String, queue_size=10)

    def update(self):
        start_timer = default_timer()

        # encode data as json string
        json_data_string = serializer.encode(self.get_cas().annotations)

        # publish encoded data
        self.pub.publish(json_data_string)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
