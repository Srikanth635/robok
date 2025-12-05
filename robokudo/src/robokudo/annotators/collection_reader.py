from dataclasses import dataclass
from timeit import default_timer as timer

import py_trees
import robokudo.io
import robokudo.cas
import robokudo.annotators



class CollectionReaderAnnotator(robokudo.annotators.core.BaseAnnotator):
    """
    The CollectionReaderAnnotator s usually the first annotator in the pipeline.
    Its main task is the reading of sensor data and  setting it into the CAS.
    The collection reader itself doesn't know how to read sensor data.
    For this, it uses a separate class 'CollectionReader' which is having camera interfaces
    that know how to deal with each sensor.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):

        def __init__(self, camera_config, camera_interface):
            class Parameters:
                def __init__(self):
                    self.camera_config = camera_config
                    self.camera_interface = camera_interface

            self.parameters = Parameters()

    def __init__(self, descriptor, name="CollectionReader"):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

        self.collection_readers = [descriptor]
        self.start_timer = None
        self.iterations_since_last_data = 0
        self.iterations_since_last_data_warn_threshold = 40

    def setup(self, timeout=None, node=None, visitor=None):
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

        # Clear all feedback messages when Collection Reader starts over
        assert (isinstance(self.parent, py_trees.composites.Sequence))
        for child in self.parent.children:
            child.feedback_message = ''

    def add_collection_reader(self, descriptor: Descriptor):
        """
        Add a descriptor to the collection reader to read sensor data from another camera interface.
        """
        interface_type = descriptor.parameters.camera_interface.interface_type
        self.collection_readers.append(descriptor)
        self.logger.debug(f"added descriptor to collection readers with camera interface '{interface_type}'")

    def update(self):
        """
        Called every time the behavior is ticked.
        """

        if self.start_timer is None:
            self.start_timer = timer()

        all_crs_have_data = True
        for collection_reader in self.collection_readers:
            all_crs_have_data = all_crs_have_data & collection_reader.parameters.camera_interface.has_new_data()

        if all_crs_have_data:
            self.iterations_since_last_data = 0
            self.rk_logger.debug("%s.update(): All CRs have new data! Creating a new CAS." % self.__class__.__name__)
            end_timer = timer()
            time_difference = (end_timer - self.start_timer)
            self.rk_logger.debug("Waited for %f seconds \n" % time_difference)
            self.start_timer = None
            pipeline = self.get_parent_pipeline()

            # Special case: If there is already a query present in this CAS, we need to temporarily save it and set
            # it in the new CAS
            query = None
            if robokudo.cas.CASViews.QUERY in pipeline.cas.views:
                query = pipeline.cas.get(robokudo.cas.CASViews.QUERY)

            # Create a fresh CAS for the pipeline
            pipeline.create_new_cas()

            # Restore any existing queries
            if query:
                pipeline.cas.set(robokudo.cas.CASViews.QUERY, query)

            for collection_reader in self.collection_readers:
                collection_reader.parameters.camera_interface.set_data(self.get_cas())

            self.feedback_message = f"Got sensor data... Waited for {time_difference} seconds"
            if self.parent:
                self.rk_logger.info("Current Behavior Tree:")
                print(py_trees.display.unicode_tree(self.parent))

            return py_trees.common.Status.SUCCESS

        else:
            self.iterations_since_last_data += 1
            self.feedback_message = "Waiting for incoming sensor data ..."
            if self.iterations_since_last_data >= self.iterations_since_last_data_warn_threshold:
                self.rk_logger.warning(
                    f"Didn't receive sensor data since {self.iterations_since_last_data} iterations.")
                for collection_reader in self.collection_readers:
                    self.rk_logger.warning(
                        f"  CR data available?: {collection_reader.parameters.camera_interface.has_new_data()}")
                self.iterations_since_last_data = 0
            return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


"""ROS1 TO ROS2 
The setup method in the ROS2 version has three parameters (timeout, node, visitor) 
n the ROS2 version, STATUS are referenced as py_trees.common.Status.RUNNING and py_trees.common.Status.SUCCESS
"""
