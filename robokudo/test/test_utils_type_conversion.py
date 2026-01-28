import numpy as np
import pytest
import sensor_msgs.msg

from robokudo.utils.type_conversion import ros_cam_info_to_dict, ros_cam_info_from_dict


class TestUtilsTypeConversion(object):
    def test_ros_cam_info_to_dict(self):
        kinect_cam_info = sensor_msgs.msg.CameraInfo()
        kinect_cam_info.width = 1024
        kinect_cam_info.height = 1280
        kinect_cam_info.k[0] = 1050.0
        kinect_cam_info.k[2] = 1050.0
        kinect_cam_info.k[4] = 639.5
        kinect_cam_info.k[5] = 479.5

        cam_info_dict = ros_cam_info_to_dict(kinect_cam_info)

        assert cam_info_dict["width"] == 1024
        assert cam_info_dict["height"] == 1280
        assert cam_info_dict["k"] == [1050.0, 0.0, 1050.0, 0.0, 639.5, 479.5, 0.0, 0.0, 0.0]

    def test_ros_cam_info_from_dict(self):
        cam_info_dict = {
            "header": {"frame_id": "camera_link", "stamp": {"secs": 100, "nsecs": 100}},
            "width": 1024, "height": 1280,
            "K": [1050.0, 0.0, 1050.0, 0.0, 639.5, 479.5, 0.0, 0.0, 0.0],
            "D": np.random.rand(5),
            "P": np.random.rand(12),
            "R": np.random.rand(9),
            "binning_x": 2.0, "binning_y": 2.0,
            "roi": {
                "x_offset": 5, "y_offset": 10, "height": 15, "width": 20, "do_rectify": True
            }
        }

        kinect_cam_info = ros_cam_info_from_dict(cam_info_dict)

        assert kinect_cam_info.header.frame_id == "camera_link"
        assert kinect_cam_info.header.stamp.sec == 100
        assert kinect_cam_info.header.stamp.nanosec == 100

        assert kinect_cam_info.width == 1024
        assert kinect_cam_info.height == 1280
        assert np.all(cam_info_dict["K"] == kinect_cam_info.k)
        assert np.all(cam_info_dict["D"] == kinect_cam_info.d)
        assert np.all(cam_info_dict["P"] == kinect_cam_info.p)

        assert kinect_cam_info.binning_x == 2.0
        assert kinect_cam_info.binning_y == 2.0

        assert kinect_cam_info.roi.x_offset == 5
        assert kinect_cam_info.roi.y_offset == 10
        assert kinect_cam_info.roi.height == 15
        assert kinect_cam_info.roi.width == 20
        assert kinect_cam_info.roi.do_rectify == True

    def test_ros_cam_info_from_dict_header_frame_id_only(self):
        cam_info_dict = {"header": {"frame_id": "camera_link"}}

        kinect_cam_info = ros_cam_info_from_dict(cam_info_dict)

        assert isinstance(kinect_cam_info, sensor_msgs.msg.CameraInfo)
        assert kinect_cam_info.header.frame_id == "camera_link"

    def test_ros_cam_info_from_dict_header_stamp_only(self):
        cam_info_dict = {"header": {"stamp": {"secs": 100, "nsecs": 100}}}

        kinect_cam_info = ros_cam_info_from_dict(cam_info_dict)

        assert isinstance(kinect_cam_info, sensor_msgs.msg.CameraInfo)
        assert kinect_cam_info.header.stamp.sec == 100
        assert kinect_cam_info.header.stamp.nanosec == 100

    def test_ros_cam_info_from_dict_empty_dict(self):
        kinect_cam_info = ros_cam_info_from_dict({})
        assert isinstance(kinect_cam_info, sensor_msgs.msg.CameraInfo)

    def test_ros_cam_info_from_dict_invalid_dict(self):
        cam_info_dict = {
            "header": {"invalid_key": "invalid_value"},
            "invalid_key": "invalid_value",
            "roi": {"invalid_key": "invalid_value"}
        }
        kinect_cam_info = ros_cam_info_from_dict(cam_info_dict)
        assert isinstance(kinect_cam_info, sensor_msgs.msg.CameraInfo)
