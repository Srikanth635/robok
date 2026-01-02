import numpy as np

from robokudo.utils.cv_helper import crop_image, get_hsv_for_rgb_color, get_hsv_for_bgr_color


def test_get_scaled_color_image_for_depth_image():
    pass


def test_get_scale_coordinates():
    pass


def test_get_hsv_for_rgb_color():
    cases = [
        # All cannels the same
        {
            "rgb": (0, 0, 0),
            "hsv": (0, 0, 0)
        },
        {
            "rgb": (255, 255, 255),
            "hsv": (0, 0, 255)
        },
        {
            "rgb": (int(255 / 2), int(255 / 2), int(255 / 2)),
            "hsv": (0, 0, int(255 / 2))
        },
        # Only red
        {
            "rgb": (255, 0, 0),
            "hsv": (0, 255, 255)
        },
        # Only green
        {
            "rgb": (0, 255, 0),
            "hsv": (85, 255, 255)
        },
        # Only blue
        {
            "rgb": (0, 0, 255),
            "hsv": (171, 255, 255)
        }
    ]

    for case in cases:
        hsv = get_hsv_for_rgb_color(case["rgb"])
        assert np.all(hsv == case["hsv"]), f"Expected HSV {case['hsv']} but got {hsv}"


def test_get_hsv_for_bgr_color():
    cases = [
        # All cannels the same
        {
            "bgr": (0, 0, 0),
            "hsv": (0, 0, 0)
        },
        {
            "bgr": (255, 255, 255),
            "hsv": (0, 0, 255)
        },
        {
            "bgr": (int(255 / 2), int(255 / 2), int(255 / 2)),
            "hsv": (0, 0, int(255 / 2))
        },
        # Only red
        {
            "bgr": (0, 0, 255),
            "hsv": (0, 255, 255)
        },
        # Only green
        {
            "bgr": (0, 255, 0),
            "hsv": (85, 255, 255)
        },
        # Only green
        {
            "bgr": (255, 0, 0),
            "hsv": (171, 255, 255)
        }
    ]

    for case in cases:
        hsv = get_hsv_for_bgr_color(case["bgr"])
        assert np.all(hsv == case["hsv"]), f"Expected HSV {case['hsv']} but got {hsv}"


def test_draw_rectangle_around_center():
    pass


def test_clamp_bounding_rect():
    pass
