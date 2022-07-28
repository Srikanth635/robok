from dataclasses import dataclass


@dataclass
class CameraConfig:
    # camera
    interface_type = "Kinect"
    depthOffset = 0
    filterBlurredImages = True

    # camera topics
    topic_depth = "/kinect_head/depth_registered/image_raw/compressedDepth"
    topic_color = "/kinect_head/rgb/image_color/compressed"
    topic_cam_info = "/kinect_head/rgb/camera_info"
    depthHints = "compressedDepth"
    colorHints = "compressed"

    # tf
    tf_from = "/head_mount_kinect_rgb_optical_frame"
    tf_to = "/map"
    lookup_viewpoint = True
    only_stable_viewpoints = True
    max_viewpoint_distance = 0.01
    max_viewpoint_rotation = 1.0
    semantic_map = "semantic_map_iai_kitchen.yaml"