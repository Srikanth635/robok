from dataclasses import dataclass

"""
Camera config for the camera-in-hand on the Toyota HSR robot.
"""


@dataclass
class CameraConfig:
    # camera
    interface_type = "ROSCameraWithoutDepthInterface"
    depthOffset = 0
    rotate_image = '90_ccw'  # Possible values: None, '90_ccw', '90_cw', '180' with ccw = counter-clockwise, cw = clockwise
    # filterBlurredImages = True

    # camera topics
    # topic_color = "hsrb/hand_camera/image_rect_color"
    topic_color = "/hsrb/hand_camera/image_raw"
    topic_cam_info = "/hsrb/hand_camera/camera_info"
    # color_hints = "compressed"

    # tf
    tf_from = "/hand_camera_frame"
    tf_to = "/map"
    lookup_viewpoint = False  # TODO: CHange this for TODO for viewpoint of cam in world
    only_stable_viewpoints = True
    max_viewpoint_distance = 0.01
    max_viewpoint_rotation = 1.0
    semantic_map = "semantic_map_iai_kitchen.yaml"
