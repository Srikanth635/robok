from dataclasses import dataclass


@dataclass
class CameraConfig:
    # camera
    interface_type = "Kinect"
    depthOffset = 0
    filterBlurredImages = True
    # If the resolution of the depth image differs from the color image, we need to define the factor for (x, y).
    # Example: (0.5,0.5) for a 640x480 depth image compared to a 1280x960 rgb image Otherwise, just put (1,1) here
    color2depth_ratio = (1, 1)
    hi_res_mode = False

    # camera topics
    topic_depth = "/xtion/depth_registered/image_raw/compressedDepth"
    topic_color = "/xtion/rgb/image_raw/compressed"
    topic_cam_info = "/xtion/rgb/camera_info"
    depth_hints = "compressedDepth"
    color_hints = "compressed"

    # tf
    tf_from = "/xtion_rgb_optical_frame"
    tf_to = "/odom"
    lookup_viewpoint = False
    only_stable_viewpoints = True
    max_viewpoint_distance = 0.01
    max_viewpoint_rotation = 1.0
    semantic_map = "semantic_map_iai_kitchen.yaml"
