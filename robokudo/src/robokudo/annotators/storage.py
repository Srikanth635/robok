"""
This module provides method to store sensor data into a mongo db and also read it back.
This way you can work on recorded data without having to use bag files.
"""

import copy
import io
import sys

from pymongo import MongoClient
from timeit import default_timer

import py_trees

import robokudo.annotators.outputs
from robokudo.cas import CASViews
import numpy


class Storage:
    def __init__(self):
        client = MongoClient()
        self.db = client.rk_scenes

    def nd_array_to_numpy_binary(arr):
        memfile = io.BytesIO()
        numpy.save(memfile, arr)
        return memfile.getvalue()

    def numpy_binary_to_nd_array(bin):
        memfile = io.BytesIO()
        memfile.write(bin)
        memfile.seek(0)
        return numpy.load(memfile)

    # TODO This should be overwritable in the Descriptor/Config. Atleast the Views you want to save/restore.
    view_configuration = {
        'color_image': {
            'to_mongo': lambda x: Storage.nd_array_to_numpy_binary(x),
            'from_mongo': lambda x: Storage.numpy_binary_to_nd_array(x),
        },
        'depth_image': {
            'to_mongo': lambda x: Storage.nd_array_to_numpy_binary(x),
            'from_mongo': lambda x: Storage.numpy_binary_to_nd_array(x),
        },
        'color2depth_ratio': {
            'from_mongo': lambda x: tuple(x),  # mongodb will serialize and load to lists
        },
    }

    def store_views_in_mongo(self, cas: robokudo.cas.CAS):
        """
        Store the views present in cas.views.
        Please note that this method will change cas. So make a deepcopy if you want to leave your
        true CAS untouched!
        :param cas: CAS to persist. Will be changed in the process.
        """
        for view in Storage.view_configuration:
            if view not in cas['views']:
                print(f'You want to store view "{view}" but it is not in the CAS. Ignoring...')
                continue

            # get a transform function or get identity function if no special function is set
            to_mongo_fun = Storage.view_configuration[view].get('to_mongo', lambda x: x)
            mongo_view_data = to_mongo_fun(cas['views'][view])
            # Construct the document (record) we want to save in the DB
            mongo_view_document = {
                'data': mongo_view_data
            }
            result = self.db[view].insert_one(mongo_view_document)
            if not result.acknowledged:
                print(f'Mongo DB Error when trying to store view "{view}"')
                sys.exit(1)

            cas['view_ids'][view] = result.inserted_id

    def store_views_from_mongo_in_cas(self, cas_document):
        for view_name, view_id in cas_document['view_ids'].items():
            view_document = self.db[view_name].find_one({'_id': view_id})
            if not view_document:
                print(f"Couldn't find View '{view_name}' with id={view_id}")
                sys.exit(1)
            # Put the view document into the CAS we are restoring - Respect transform method if present
            from_mongo_fun = Storage.view_configuration[view_name].get('from_mongo', lambda x: x)
            view_data = from_mongo_fun(view_document['data'])
            cas_document['views'][view_name] = view_data

    def generate_dict_from_real_cas(self, cas: robokudo.cas.CAS):
        """
        Generate dict that we can put in mongo from CAS
        :param persist_cas:
        :return:
        """
        dict = {}
        dict['timestamp'] = cas.timestamp
        dict['timestamp_readable'] = cas.timestamp_readable

        # TODO to support annotations, we have to convert these to dicts/something-mongo-understands in the future.
        dict['annotations'] = cas.annotations

        dict['views'] = cas.views

        return dict

    def store_cas_dict(self, cas_dict):
        return self.db.cas.insert_one(cas_dict)


class StorageWriter(robokudo.annotators.core.BaseAnnotator):
    def __init__(self, name="StorageWriter"):
        """
        Default construction. Minimal one-time init!
        """
        super(StorageWriter, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.storage = Storage()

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
            sys.exit(1)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
