import rospy_message_converter.message_converter


def ros_cam_info_to_dict(cam_info):
    return rospy_message_converter.message_converter.convert_ros_message_to_dictionary(cam_info)


def ros_cam_info_from_dict(dict_cam_info):
    return rospy_message_converter.message_converter.convert_dictionary_to_ros_message('sensor_msgs/CameraInfo',
                                                                                       dict_cam_info)
