import io
import os
import pickle
import sys
import open3d as o3d
from typing import Optional, Any, Dict, Callable

import numpy
import rospy
import rospy_message_converter.message_converter
from pymongo import MongoClient

import robokudo.analysis_engine
import robokudo.cas


class Storage:
    """
    This class holds the main interface code between RoboKudo and the MongoDB database.
    The latter can be used to store perceived data and also CAS views that you have specified.
    Here we also handle the conversion between concrete, non-standard classes (o3d data, RK types)
    and the representation that MongoDB can store (mainly Dict).
    """

    class Serializer:
        """
        TODO: Make this just the main interface to get serializers,
              but refactor the actual serialization into own classes.
        """
        # Registry for custom serializers/deserializers
        _SERIALIZER_REGISTRY: Dict[type, Dict[str, Callable]] = None

        @staticmethod
        def load_serializers():
            Storage.Serializer.register_type(target_type=o3d.geometry.PointCloud,
                                             serializer=Storage.Serializer.serialize_point_cloud,
                                             deserializer=Storage.Serializer.deserialize_point_cloud)

        @staticmethod
        def serializer_registry():
            if Storage.Serializer._SERIALIZER_REGISTRY is None:
                Storage.Serializer._SERIALIZER_REGISTRY = {}
                Storage.Serializer.load_serializers()

            return Storage.Serializer._SERIALIZER_REGISTRY

        @staticmethod
        def register_type(target_type: type, serializer: Callable, deserializer: Callable):
            """Register custom serialization and deserialization functions for a type."""
            Storage.Serializer.serializer_registry()[target_type] = {
                "serializer": serializer,
                "deserializer": deserializer,
            }

        @staticmethod
        def serialize_point_cloud(point_cloud: o3d.geometry.PointCloud) -> Dict[str, Optional[numpy.ndarray]]:
            """
            Serialize an Open3D PointCloud object into a dictionary.

            Args:
                point_cloud (o3d.geometry.PointCloud): The PointCloud object to serialize.

            Returns:
                Dict[str, Optional[np.ndarray]]: A dictionary containing the point cloud data (points, colors, normals).
            """
            return {
                "type": "open3d.geometry.PointCloud",
                "points": numpy.asarray(point_cloud.points),
                "colors": numpy.asarray(point_cloud.colors) if point_cloud.has_colors() else None,
                "normals": numpy.asarray(point_cloud.normals) if point_cloud.has_normals() else None,
            }

        @staticmethod
        def deserialize_point_cloud(data: Dict[str, Optional[numpy.ndarray]]) -> o3d.geometry.PointCloud:
            """
            Deserialize a dictionary into an Open3D PointCloud object.

            Args:
                data (Dict[str, Optional[np.ndarray]]): A dictionary containing the point cloud data.

            Returns:
                o3d.geometry.PointCloud: The reconstructed PointCloud object.
            """
            point_cloud = o3d.geometry.PointCloud()
            point_cloud.points = o3d.utility.Vector3dVector(data["points"])
            if data["colors"] is not None:
                point_cloud.colors = o3d.utility.Vector3dVector(data["colors"])
            if data["normals"] is not None:
                point_cloud.normals = o3d.utility.Vector3dVector(data["normals"])
            return point_cloud

    BLACKLISTED_TYPES = (type(lambda x: x),)  # Example: functions

    def is_blacklisted(obj):
        """Check if an object is of a blacklisted type."""
        return isinstance(obj, Storage.BLACKLISTED_TYPES)

    def preprocess_for_pickle(obj):
        """
        Recursively preprocess a nested structure to make it pickleable.
        - Traverses dictionaries, lists, tuples, and custom objects.
        - Replaces blacklisted or unpicklable objects with `None` (or other placeholder).
        """
        if Storage.is_blacklisted(obj):
            return None  # Replace blacklisted objects

        # if isinstance(obj, o3d.geometry.PointCloud):
        #     return Storage.Serializer.serialize_point_cloud(obj)
        #
        obj_type = type(obj)
        if obj_type in Storage.Serializer.serializer_registry():
            # Use custom serializer if the type is registered
            serializer = Storage.Serializer.serializer_registry()[obj_type]["serializer"]
            return serializer(obj)

        if isinstance(obj, dict):
            return {key: Storage.preprocess_for_pickle(value) for key, value in obj.items()}

        if isinstance(obj, list):
            return [Storage.preprocess_for_pickle(item) for item in obj]

        if isinstance(obj, tuple):
            return tuple(Storage.preprocess_for_pickle(item) for item in obj)

        if hasattr(obj, "__dict__"):  # Check if the object has attributes to traverse
            # Create a shallow copy and process its attributes
            obj_copy = obj.__class__.__new__(obj.__class__)  # Create an empty instance
            for key, value in obj.__dict__.items():
                setattr(obj_copy, key, Storage.preprocess_for_pickle(value))
            return obj_copy

        # For other cases, check if the object is picklable
        try:
            pickle.dumps(obj)
            return obj
        except (pickle.PickleError, TypeError):
            return None  # Replace unpicklable objects
    @staticmethod
    def instantiate_mongo_client():
        # Fetch environment variables which might have been used to configure
        # another MongoDB Host and Port
        # This was originally introduced to support unit tests.
        mongo_host = os.getenv("RK_MONGO_HOST", "localhost")
        mongo_port = int(os.getenv("RK_MONGO_PORT", 27017))

        return MongoClient(host=mongo_host, port=mongo_port)

    @DeprecationWarning  # Use ListReader instead for better pymongo compatibility across versions
    class Reader:
        def __init__(self, db_name):
            client = Storage.instantiate_mongo_client()

            self.db_reader = client[db_name]
            self.reset_cursor()

        def reset_cursor(self):
            self.cursor = self.db_reader.cas.find()

        def collection_has_frames(self):
            return self.db_reader.cas.find().alive

        def cursor_has_frames(self):
            return self.cursor.alive

        def get_next_frame(self) -> Optional[dict]:
            if not self.cursor_has_frames():
                return None

            return self.cursor.next()

    class ListReader:
        """
        Database Model class that reads all matching records into a list which is used to iterate over the data.
        This allows to easily combine the reading of DB records in conjunction with the way the CollectionReader
        is checking for new data.
        """

        def __init__(self, db_name):
            client = Storage.instantiate_mongo_client()
            self.db_reader = client[db_name]
            self.index = None
            self.data = []

            self.reset_cursor()

        def reset_cursor(self):
            self.data.clear()
            for data in self.db_reader.cas.find():
                self.data.append(data)

            if len(self.data) > 0:
                self.index = 0
            else:
                self.index = None

        def cursor_has_frames(self):
            return self.index < len(self.data)

        def get_next_frame(self) -> Optional[dict]:
            if not self.cursor_has_frames():
                return None

            data = self.data[self.index]
            self.index += 1

            return data

    def __init__(self, db_name):
        self.db_name = db_name
        self.client = Storage.instantiate_mongo_client()
        self.db = self.client[db_name]

    def drop_database(self):
        self.client.drop_database(self.db_name)

    def nd_array_to_numpy_binary(arr):
        memfile = io.BytesIO()
        numpy.save(memfile, arr)
        return memfile.getvalue()

    def numpy_binary_to_nd_array(bin):
        memfile = io.BytesIO()
        memfile.write(bin)
        memfile.seek(0)
        return numpy.load(memfile)

    # @DeprecationWarning("Use robokudo.utils.type_conversion in the future.")
    def ros_cam_info_to_mongo(cam_info):
        return rospy_message_converter.message_converter.convert_ros_message_to_dictionary(cam_info)

    # @DeprecationWarning("Use robokudo.utils.type_conversion in the future.")
    def ros_cam_info_from_mongo(mongo_cam_info):
        return rospy_message_converter.message_converter.convert_dictionary_to_ros_message('sensor_msgs/CameraInfo',
                                                                                           mongo_cam_info)

    def rk_stamped_transform_to_mongo(stamped_transform):
        result = stamped_transform.__dict__
        time = result['timestamp']  # this is a ros type that has no __dict__
        result['timestamp'] = {
            'secs': time.secs,
            'nsecs': time.nsecs,
        }
        return result

    def rk_stamped_transform_from_mongo(stamped_transform_dict):
        pass
        st = robokudo.types.tf.StampedTransform()
        st.rotation = stamped_transform_dict['rotation']
        st.translation = stamped_transform_dict['translation']
        st.frame = stamped_transform_dict['frame']
        st.child_frame = stamped_transform_dict['child_frame']
        st.timestamp = rospy.Time(
            secs=stamped_transform_dict['timestamp']['secs'],
            nsecs=stamped_transform_dict['timestamp']['nsecs'],
        )

        return st

    # TODO Have a seperate module for conversion handling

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
        'cam_info': {
            'to_mongo': lambda x: Storage.ros_cam_info_to_mongo(x),
            'from_mongo': lambda x: Storage.ros_cam_info_from_mongo(x),
        },
        'viewpoint_cam_to_world': {
            'to_mongo': lambda x: Storage.rk_stamped_transform_to_mongo(x),
            'from_mongo': lambda x: Storage.rk_stamped_transform_from_mongo(x),
        }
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

    def store_views_from_mongo_in_cas(self, cas_document: dict):
        for view_name, view_id in cas_document['view_ids'].items():
            view_document = self.db[view_name].find_one({'_id': view_id})
            if not view_document:
                print(f"Couldn't find View '{view_name}' with id={view_id}")
                sys.exit(1)
            # Put the view document into the CAS we are restoring - Respect transform method if present
            from_mongo_fun = Storage.view_configuration[view_name].get('from_mongo', lambda x: x)
            view_data = from_mongo_fun(view_document['data'])
            cas_document['views'][view_name] = view_data

    def store_annotations_from_mongo_in_cas(self, cas_document: dict, cas: robokudo.cas.CAS):
        """
        Restore the annotations from the database and insert them into the CAS.
        If no (pickled) annotations are available, cas will be untouched.

        :param cas_document: A dict representing a frame of a CAS in the database
        :param cas: The robokudo.cas.CAS instance where the annotations shall be inserted to
        """
        if isinstance(cas_document['annotations'], bytes):
            cas.annotations = pickle.loads(cas_document['annotations'])

    def generate_dict_from_real_cas(self, cas: robokudo.cas.CAS):
        """
        Generate dict that we can put in mongo from CAS
        :param cas: Input CAS that should be used to create a dict-representation of it.
        :return: A dict with references to parts of the input CAS.
        """
        # TODO to support annotations, we have to convert these to dicts/something-mongo-understands in the future.

        annotations = cas.annotations
        cleaned_annotations = Storage.preprocess_for_pickle(annotations)  # Without any types that can't be pickled
        serialized_annotations = pickle.dumps(cleaned_annotations)

        result = {'timestamp': cas.timestamp, 'timestamp_readable': cas.timestamp_readable,
                  'annotations': serialized_annotations, 'views': cas.views}

        return result

    def store_cas_dict(self, cas_dict):
        return self.db.cas.insert_one(cas_dict)
