import copy
from timeit import default_timer
import py_trees
import robokudo.annotators.outputs
import robokudo.io.storage


class StorageWriter(robokudo.annotators.core.BaseAnnotator):
    """
    This module provides methods to store sensor data into a mongo db.
    This way you can work on recorded data without having to use bag files.
    """
    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.db_name = "rk_scenes"  # database name
                self.drop_database_on_storage = True  # True or False to wipe the database completely before
                # recording data
        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="StorageWriter", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.storage = robokudo.io.storage.Storage(self.descriptor.parameters.db_name)

        # Wipe the database completely before recording data
        # TODO Make this a parameter(on/off) in the descriptor
        if self.descriptor.parameters.drop_database_on_storage:
            self.storage.drop_database()

    def update(self):
        start_timer = default_timer()

        persist_cas = copy.deepcopy(self.get_cas())

        flat_cas = self.storage.generate_dict_from_real_cas(persist_cas)
        flat_cas['view_ids'] = {}

        # step 1: persist each view
        self.storage.store_views_in_mongo(flat_cas)

        # step 2: persist cas and pointers to each view
        del flat_cas['views']
        result = self.storage.store_cas_dict(flat_cas)
        if not result.acknowledged:
            print(f'mongo db error when trying to store cas')
            return py_trees.common.Status.FAILURE

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS
