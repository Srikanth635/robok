import re
import json

import cv2
import rospkg

import robokudo.io.camera_interface
import robokudo.io.storage
import robokudo.utils.type_conversion
from pathlib import Path

from robokudo.cas import CASViews


class FileReaderInterface(robokudo.io.camera_interface.CameraInterface):
    """
    CameraInterface that can read stored data from your local filesystem.
    Data must be read from a directory that shall have the following files:
      - rk_TIMESTAMP_color.jpg
      - rk_TIMESTAMP_depth.png
      - rk_TIMESTAMP_cam_info.json
    Please note that rk_ is the default prefix, but could be changed.

    Data from the filesystem is read once during initialization.

    Please consider using the StorageReaderInterface, as we rather focus on developing that interface.
    This interface is mostly used for simple use cases in unit tests, small demos, etc.
    """

    def __init__(self, camera_config):
        super().__init__(camera_config)
        self.initialized = False

        # Compute the targeted directory by considering the target_ros_package variable
        if camera_config.target_ros_package:
            rospack = rospkg.RosPack()
            try:
                package_path = Path(rospack.get_path(camera_config.target_ros_package))
            except:
                raise Exception(
                    f"FileReaderInterface: ROS package with name '{camera_config.target_ros_package}' does not exist. "
                    f"Please adjust your camera config.")
            else:
                target_dir_path = package_path.joinpath(camera_config.target_dir)
                if not target_dir_path.exists() or not self.target_dir_path.is_dir():
                    raise Exception(f"{str(target_dir_path)} is not existing or not a directory.")

                self.target_dir = str(target_dir_path)
                self.target_dir_path = target_dir_path
        else:
            if not camera_config.target_dir:
                raise Exception(
                    f"FileReaderInterface: target_ros_package AND target_dir not properly set. Check CameraConfig")

            self.target_dir = camera_config.target_dir
            self.target_dir_path = Path(self.target_dir)

        self.filename_prefix = "rk_"  # make sure that this matches the FileReader filename_prefix

        self.loaded_paths = dict()
        self.loaded_data = dict()

        # Matching all files with the set prefix and the timestamp
        file_paths_found = [x for x in sorted(self.target_dir_path.glob(f"{self.filename_prefix}*"))]

        # Insert files into self.loaded_data and self.loaded_paths, hashed by the timestamp in the filename
        file_path: Path
        for file_path in file_paths_found:
            # Lookup the timestamp from the filename. Match also by the prefix, but ignore it by having a capture
            # group for the actual timestamp with '()'
            # Additionally, capture the 'type' of the data (e.g. color, depth, cam_info, etc.)
            regexp_result = re.search(rf"{self.filename_prefix}([0-9\.]+)_(.*)\.", file_path.name)
            if not regexp_result:
                continue
            matched_timestamp = regexp_result.groups()[0]
            matched_data_type = regexp_result.groups()[1]
            if matched_timestamp not in self.loaded_paths:
                self.loaded_paths[matched_timestamp] = dict()
                self.loaded_data[matched_timestamp] = dict()

            self.loaded_paths[matched_timestamp][matched_data_type] = file_path

            # Load the actual content
            if matched_data_type == "color" or matched_data_type == "depth":
                self.loaded_data[matched_timestamp][matched_data_type] = cv2.imread(str(file_path))
            elif matched_data_type == "cam_info":
                with open(str(file_path)) as fp:
                    cam_info_json = json.load(fp)
                    self.loaded_data[matched_timestamp][matched_data_type] = \
                        robokudo.utils.type_conversion.ros_cam_info_from_dict(cam_info_json)

        self.initialized = True
        self.data_iterator = iter(self.loaded_data)

    def has_new_data(self):
        if not self.initialized:
            return False

        loop = True

        # TODO add looping functionality
        try:
            data = next(self.data_iterator)
        except StopIteration:
            if loop and len(self.loaded_data) > 0:
                # re-initialize iterator to yield data next time
                self.data_iterator = iter(self.loaded_data)

            return False

        print(data)
        # print True

        return False  # TODO change

        ## Check if we have to reinitialize the cursor after we hit the end of the recorded data
        # if self.camera_config.loop and not self.reader.cursor_has_frames():
        #    self.reader.reset_cursor()

        # return self.reader.cursor_has_frames()

    def set_data(self, cas: robokudo.cas.CAS):
        pass
