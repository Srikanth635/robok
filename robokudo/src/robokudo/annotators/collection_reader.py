import py_trees
from timeit import default_timer as timer

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.io
import robokudo.io.collection_reader


class CollectionReaderAnnotator(robokudo.annotators.core.BaseAnnotator):
    """
    The CollectionReaderAnnotator s usually the first annotator in the pipeline.
    Its main task is the reading of sensor data and  setting it into the CAS.
    The collection reader itself doesn't know how to read sensor data.
    For this, it uses a separate class 'CollectionReader' which is having camera interfaces
    that know how to deal with each sensor.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                import robokudo.descriptors.camera_configs.config_kinect_robot_wo_transform
                self.camera_config = robokudo.descriptors.camera_configs.config_kinect_robot_wo_transform.CameraConfig()

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="CollectionReader", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(CollectionReaderAnnotator, self).__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

        self.collection_readers = []
        self.start_timer = None

    def setup(self, timeout):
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

        # TODO check against proper config
        if len(self.collection_readers) == 0:
            new_collection_reader = robokudo.io.collection_reader.CollectionReader(self.descriptor.parameters.camera_config)
            self.collection_readers.append(new_collection_reader)

            for collection_reader in self.collection_readers:
                collection_reader.init()

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        # self.feedback_message = "Got sensor data!"
        # # Create a new CAS
        # blackboard = py_trees.Blackboard()
        # cas = robokudo_bt.cas.CAS()
        # cas.percepts = [time.time()]
        # blackboard.set("CAS", cas)

        if self.start_timer is None:
            self.start_timer = timer()

        all_crs_have_data = True
        for collection_reader in self.collection_readers:
            all_crs_have_data = all_crs_have_data & collection_reader.camera_interface.has_new_data()

        if all_crs_have_data:
            self.rk_logger.debug("%s.update(): All CRs have new data! Creating a new CAS." % self.__class__.__name__)
            end_timer = timer()
            print("Waited for %f seconds \n" % (end_timer - self.start_timer))
            self.start_timer = None
            pipeline = self.get_parent_pipeline()
            pipeline.create_new_cas()

            for collection_reader in self.collection_readers:
                collection_reader.camera_interface.set_data(self.get_cas())

            self.feedback_message = "Got sensor data..."
            return py_trees.Status.SUCCESS
        else:
            self.feedback_message = "Waiting for incoming sensor data ..."
            return py_trees.Status.RUNNING

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
