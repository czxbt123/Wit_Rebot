import cv2
import numpy as np

from yolo.wit_yolo.runtime import (
    banana_grasp_pixel,
    Detection,
    YoloERuntime,
    dilate_mask,
    draw_detections,
    erode_mask,
)


def detection(name: str, score: float) -> Detection:
    return Detection(name, score, (0, 0, 1, 1), np.ones((2, 2), dtype=bool))


def test_selects_highest_scoring_requested_class():
    values = [detection("cup", 0.4), detection("bottle", 0.9), detection("cup", 0.7)]
    selected = YoloERuntime.select(values, "CUP")
    assert selected is values[2]


def test_dilate_mask_expands_center_pixel():
    mask = np.zeros((5, 5), dtype=bool)
    mask[2, 2] = True
    expanded = dilate_mask(mask, 1)
    assert expanded.sum() == 5


def test_erode_mask_removes_boundary_pixels():
    mask = np.zeros((7, 7), dtype=bool)
    mask[1:6, 1:6] = True
    reduced = erode_mask(mask, 1)
    assert reduced.sum() < mask.sum()
    assert reduced[3, 3]


def test_hidden_mask_keeps_original_pixels_but_still_draws_box():
    image = np.zeros((8, 8, 3), dtype=np.uint8)
    item = Detection("cup", 0.9, (1, 1, 6, 6), np.ones((8, 8), dtype=bool))
    shown = draw_detections(image, [item], show_masks=True)
    hidden = draw_detections(image, [item], show_masks=False)
    assert shown[7, 7].any()
    assert not hidden[7, 7].any()
    assert hidden[1, 1].any()


def test_banana_grasp_pixel_stays_in_thick_central_section():
    mask = np.zeros((160, 220), dtype=np.uint8)
    # A curved, tapered object with two thick lobes.  The selected point must
    # remain inside the narrow middle section instead of jumping to an end.
    curve = np.array([[30, 35], [65, 60], [105, 90], [155, 95], [195, 70]], np.int32)
    cv2.polylines(mask, [curve], False, 1, 26)
    x, y = banana_grasp_pixel(mask.astype(bool))
    assert mask[y, x]
    assert 80 <= x <= 145
