"""
MongoDB storage interface for RoboKudo.

This module provides the core interface between RoboKudo and MongoDB for storing
and retrieving sensor data and annotations. It supports:

* Serialization of complex data types
* Conversion between ROS and MongoDB formats
* Efficient binary storage of numpy arrays
* Configurable view storage and restoration
* Thread-safe database operations

The module handles:

* RGB-D camera data
* Camera calibration information
* ROS messages and transforms
* Open3D data structures
* Custom RoboKudo types
"""
import io
import os
import sys
import open3d as o3d
from typing import Optional, Any, Dict, Callable, Union

import numpy
import rospy
import rospy_message_converter.message_converter
from pymongo import MongoClient

import robokudo.analysis_engine
from robokudo.cas import CAS, CASViews
import robokudo.utils.serialization as serializer


class Storage:
    """
    Main interface between RoboKudo and MongoDB.

    This class handles storage and retrieval of sensor data and CAS views in
    MongoDB. It provides conversion utilities between RoboKudo's native data
    types and MongoDB-compatible formats.

    :ivar db_name: Name of the MongoDB database
    :type db_name: str
    :ivar client: MongoDB client connection
    :type client: pymongo.MongoClient
    :ivar db: MongoDB database instance
    :type db: pymongo.database.Database
    """

    BLACKLISTED_TYPES = (type(lambda x: x),)  # Example: functions

    @staticmethod
    def is_blacklisted(obj):
        """
        Check if an object is of a blacklisted type.

        :param obj: Object to check
        :type obj: Any
        :return: True if object type is blacklisted, False otherwise
        :rtype: bool
        """
        return isinstance(obj, Storage.BLACKLISTED_TYPES)

    @staticmethod
    def instantiate_mongo_client():
        """
        Create a MongoDB client instance.

        Uses environment variables RK_MONGO_HOST and RK_MONGO_PORT if set,
        otherwise defaults to localhost:27017.

        :return: MongoDB client instance
        :rtype: pymongo.MongoClient
        """
        # Fetch environment variables which might have been used to configure
        # another MongoDB Host and Port
        # This was originally introduced to support unit tests.
        mongo_host = os.getenv("RK_MONGO_HOST", "localhost")
        mongo_port = int(os.getenv("RK_MONGO_PORT", 27017))

        return MongoClient(host=mongo_host, port=mongo_port)

    @DeprecationWarning  # Use ListReader instead for better pymongo compatibility across versions
    class Reader:
        """
        Deprecated cursor-based MongoDB reader.

        .. deprecated:: Use ListReader instead for better pymongo compatibility
        """

        def __init__(self, db_name):
            """
            Initialize the reader.

            :param db_name: Name of the MongoDB database
            :type db_name: str
            """
            client = Storage.instantiate_mongo_client()

            self.db_reader = client[db_name]
            self.reset_cursor()

        def reset_cursor(self):
            """Reset the cursor to the start of the collection."""
            self.cursor = self.db_reader.cas.find()

        def collection_has_frames(self):
            """
            Check if collection has any frames.

            :return: True if frames exist, False otherwise
            :rtype: bool
            """
            return self.db_reader.cas.find().alive

        def cursor_has_frames(self):
            """
            Check if cursor has more frames.

            :return: True if more frames exist, False otherwise
            :rtype: bool
            """
            return self.cursor.alive

        def get_next_frame(self) -> Optional[dict]:
            """
            Get the next frame from the cursor.

            :return: Next frame data or None if no more frames
            :rtype: dict or None
            """
            if not self.cursor_has_frames():
                return None

            return self.cursor.next()

    class ListReader:
        """
        List-based MongoDB reader.

        This class reads all matching records into a list for iteration,
        providing better compatibility across pymongo versions and simpler
        cursor management.

        :ivar db_reader: MongoDB database instance
        :type db_reader: pymongo.database.Database
        :ivar index: Current position in data list
        :type index: int or None
        :ivar data: List of loaded documents
        :type data: list
        """

        def __init__(self, db_name):
            """
            Initialize the list reader.

            :param db_name: Name of the MongoDB database
            :type db_name: str
            """
            client = Storage.instantiate_mongo_client()
            self.db_reader = client[db_name]
            self.index = None
            self.data = []

            self.reset_cursor()

        def reset_cursor(self):
            """
            Reset the reader state.

            Clears and reloads all documents from the database.
            """
            self.data.clear()
            for data in self.db_reader.cas.find():
                self.data.append(data)

            if len(self.data) > 0:
                self.index = 0
            else:
                self.index = None

        def cursor_has_frames(self):
            """
            Check if more frames are available.

            :return: True if more frames exist, False otherwise
            :rtype: bool
            """
            return self.index < len(self.data)

        def get_next_frame(self) -> Optional[dict]:
            """
            Get the next frame from the data list.

            :return: Next frame data or None if no more frames
            :rtype: dict or None
            """
            if not self.cursor_has_frames():
                return None

            data = self.data[self.index]
            self.index += 1

            return data

    def __init__(self, db_name):
        """
        Initialize the storage interface.

        :param db_name: Name of the MongoDB database
        :type db_name: str
        """
        self.db_name = db_name
        self.client = Storage.instantiate_mongo_client()
        self.db = self.client[db_name]

    def drop_database(self):
        """Drop the entire database."""
        self.client.drop_database(self.db_name)

    @staticmethod
    def nd_array_to_numpy_binary(arr):
        """
        Convert numpy array to binary format for storage.

        :param arr: Numpy array to convert
        :type arr: numpy.ndarray
        :return: Binary representation of array
        :rtype: bytes
        """
        memfile = io.BytesIO()
        numpy.save(memfile, arr)
        return memfile.getvalue()

    @staticmethod
    def numpy_binary_to_nd_array(bin):
        """
        Convert binary data back to numpy array.

        :param bin: Binary data to convert
        :type bin: bytes
        :return: Reconstructed numpy array
        :rtype: numpy.ndarray
        """
        memfile = io.BytesIO()
        memfile.write(bin)
        memfile.seek(0)
        return numpy.load(memfile)

    @staticmethod
    def ros_cam_info_to_mongo(cam_info):
        """
        Convert ROS camera info to MongoDB format.

        :param cam_info: ROS camera info message
        :type cam_info: sensor_msgs.msg.CameraInfo
        :return: Dictionary representation of camera info
        :rtype: dict
        """
        return rospy_message_converter.message_converter.convert_ros_message_to_dictionary(cam_info)

    @staticmethod
    def ros_cam_info_from_mongo(mongo_cam_info):
        """
        Convert MongoDB camera info back to ROS format.

        :param mongo_cam_info: Dictionary representation of camera info
        :type mongo_cam_info: dict
        :return: ROS camera info message
        :rtype: sensor_msgs.msg.CameraInfo
        """
        return rospy_message_converter.message_converter.convert_dictionary_to_ros_message('sensor_msgs/CameraInfo',
                                                                                           mongo_cam_info)

    @staticmethod
    def camera_intrinsic_to_mongo(camera_intrinsic: o3d.camera.PinholeCameraIntrinsic) -> Dict[str, Union[int, float]]:
        """
        Convert Open3D camera intrinsics to MongoDB format.

        :param camera_intrinsic: Open3D camera intrinsics
        :type camera_intrinsic: o3d.camera.PinholeCameraIntrinsic
        :return: Dictionary representation of camera intrinsics
        :rtype: dict
        """
        intrinsic_matrix = camera_intrinsic.intrinsic_matrix       # 3 x 3
        result = {
            "width": camera_intrinsic.width,
            "height": camera_intrinsic.height,
            "fx": intrinsic_matrix[0, 0],
            "fy": intrinsic_matrix[1, 1],
            "cx": intrinsic_matrix[0, 2],
            "cy": intrinsic_matrix[1, 2]
        }
        return result

    @staticmethod
    def camera_intrinsic_from_mongo(camera_intrinsic_dict: Dict[str, Union[int, float]]) \
            -> o3d.camera.PinholeCameraIntrinsic:
        """
        Convert MongoDB camera intrinsics back to Open3D format.

        :param camera_intrinsic_dict: Dictionary representation of camera intrinsics
        :type camera_intrinsic_dict: dict
        :return: Open3D camera intrinsics
        :rtype: o3d.camera.PinholeCameraIntrinsic
        """
        return o3d.camera.PinholeCameraIntrinsic(**camera_intrinsic_dict)

    @staticmethod
    def rk_stamped_transform_to_mongo(stamped_transform):
        """
        Convert RoboKudo stamped transform to MongoDB format.

        :param stamped_transform: RoboKudo stamped transform
        :type stamped_transform: robokudo.types.tf.StampedTransform
        :return: Dictionary representation of transform
        :rtype: dict
        """
        result = stamped_transform.__dict__
        time = result['timestamp']  # this is a ros type that has no __dict__
        result['timestamp'] = {
            'secs': time.secs,
            'nsecs': time.nsecs
        }
        return result

    @staticmethod
    def rk_stamped_transform_from_mongo(stamped_transform_dict):
        """
        Convert MongoDB transform back to RoboKudo format.

        :param stamped_transform_dict: Dictionary representation of transform
        :type stamped_transform_dict: dict
        :return: RoboKudo stamped transform
        :rtype: robokudo.types.tf.StampedTransform
        """
        st = robokudo.types.tf.StampedTransform()
        st.rotation = stamped_transform_dict['rotation']
        st.translation = stamped_transform_dict['translation']
        st.frame = stamped_transform_dict['frame']
        st.child_frame = stamped_transform_dict['child_frame']
        st.timestamp = rospy.Time(
            secs=stamped_transform_dict['timestamp']['secs'],
            nsecs=stamped_transform_dict['timestamp']['nsecs']
        )

        return st

    # TODO Have a seperate module for conversion handling

    # TODO This should be overwritable in the Descriptor/Config. Atleast the Views you want to save/restore.
    view_configuration = {
        CASViews.COLOR_IMAGE: {
            'to_mongo': lambda x: Storage.nd_array_to_numpy_binary(x),
            'from_mongo': lambda x: Storage.numpy_binary_to_nd_array(x)
        },
        CASViews.DEPTH_IMAGE: {
            'to_mongo': lambda x: Storage.nd_array_to_numpy_binary(x),
            'from_mongo': lambda x: Storage.numpy_binary_to_nd_array(x)
        },
        CASViews.COLOR2DEPTH_RATIO: {
            'from_mongo': lambda x: tuple(x),  # mongodb will serialize and load to lists
        },
        CASViews.CAM_INFO: {
            'to_mongo': lambda x: Storage.ros_cam_info_to_mongo(x),
            'from_mongo': lambda x: Storage.ros_cam_info_from_mongo(x)
        },
        CASViews.CAM_INTRINSIC: {
            'to_mongo': lambda x: Storage.camera_intrinsic_to_mongo(x),
            'from_mongo': lambda x: Storage.camera_intrinsic_from_mongo(x)
        },
        CASViews.VIEWPOINT_CAM_TO_WORLD: {
            'to_mongo': lambda x: Storage.rk_stamped_transform_to_mongo(x),
            'from_mongo': lambda x: Storage.rk_stamped_transform_from_mongo(x)
        }
    }

    def store_views_in_mongo(self, cas_dict: Dict) -> None:
        """
        Store CAS views in MongoDB.

        Converts and stores each configured view in the CAS dictionary to its
        MongoDB representation. Views that are not present in the CAS are skipped.
        Note that this method modifies the input CAS dictionary.

        :param cas_dict: CAS as a dictionary to persist
        :type cas_dict: dict
        """
        for view in Storage.view_configuration:
            if view not in cas_dict['views']:
                print(f'You want to store view "{view}" but it is not in the CAS. Ignoring...')
                continue

            mongo_view_data = cas_dict['views'][view]
            if mongo_view_data is not None:
                # get a transform function or get identity function if no special function is set
                to_mongo_fun = Storage.view_configuration[view].get('to_mongo', lambda x: x)
                mongo_view_data = to_mongo_fun(mongo_view_data)

            # Construct the document (record) we want to save in the DB
            mongo_view_document = {
                'data': mongo_view_data
            }
            result = self.db[view].insert_one(mongo_view_document)
            if not result.acknowledged:
                raise Exception(f"Could not store view {view} in MongoDB")

            # Replace the view data with the ObjectId from MongoDB
            cas_dict['views'][view] = result.inserted_id

    def load_views_from_mongo_in_cas(self, cas_document: Dict) -> None:
        """
        Load views from MongoDB into a CAS document.

        Retrieves and converts each view referenced in the CAS document from its
        MongoDB representation back to its original format.

        :param cas_document: CAS document to update with loaded views
        :type cas_document: dict
        """
        for view in Storage.view_configuration:
            if view not in cas_document['views']:
                continue

            # Get the view data from MongoDB
            view_id = cas_document['views'][view]
            if view_id is None:
                continue

            view_document = self.db[view].find_one({'_id': view_id})
            if view_document is None:
                raise Exception(f"Could not find view {view} with id {view_id} in MongoDB")

            # Convert the data back to its original format
            view_data = view_document['data']
            if view_data is not None:
                # get a transform function or get identity function if no special function is set
                from_mongo_fun = Storage.view_configuration[view].get('from_mongo', lambda x: x)
                view_data = from_mongo_fun(view_data)

            cas_document['views'][view] = view_data

    def load_annotations_from_mongo_in_cas(self, cas_document: Dict, cas: CAS) -> None:
        """
        Load annotations from MongoDB into a CAS.

        Retrieves and restores annotations stored in MongoDB for the given CAS
        document.

        :param cas_document: CAS document containing annotation references
        :type cas_document: dict
        :param cas: CAS instance to update with loaded annotations
        :type cas: robokudo.cas.CAS
        """
        if 'annotations' not in cas_document:
            return

        for annotation_type, annotation_id in cas_document['annotations'].items():
            annotation_document = self.db[annotation_type].find_one({'_id': annotation_id})
            if annotation_document is None:
                raise Exception(f"Could not find annotation {annotation_type} with id {annotation_id} in MongoDB")

            cas.annotations[annotation_type] = annotation_document['data']

    def generate_dict_from_real_cas(self, cas: CAS) -> Dict:
        """
        Convert a CAS instance to a MongoDB-compatible dictionary.

        Creates a dictionary representation of the CAS that can be stored in
        MongoDB, including views and annotations.

        :param cas: CAS instance to convert
        :type cas: robokudo.cas.CAS
        :return: Dictionary representation of the CAS
        :rtype: dict
        """
        cas_dict = {
            'views': cas.views,
            'annotations': {}
        }

        # Store annotations
        for annotation_type, annotation_data in cas.annotations.items():
            if Storage.is_blacklisted(annotation_data):
                continue

            annotation_document = {
                'data': annotation_data
            }
            result = self.db[annotation_type].insert_one(annotation_document)
            if not result.acknowledged:
                raise Exception(f"Could not store annotation {annotation_type} in MongoDB")

            cas_dict['annotations'][annotation_type] = result.inserted_id

        return cas_dict

    def store_cas_dict(self, cas_dict: Dict):
        """
        Store a CAS dictionary in MongoDB.

        Stores the views and creates a CAS document in MongoDB that references
        them.

        :param cas_dict: Dictionary representation of a CAS
        :type cas_dict: dict
        :return: MongoDB ObjectId of the stored CAS document
        :rtype: bson.objectid.ObjectId
        """
        # Store views first
        self.store_views_in_mongo(cas_dict)

        # Store the CAS document that references the views
        result = self.db.cas.insert_one(cas_dict)
        if not result.acknowledged:
            raise Exception("Could not store CAS document in MongoDB")

        return result.inserted_id
