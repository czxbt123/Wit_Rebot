import unittest

import cv2

from wit_vision.calibration.charuco import BoardSpec, create_board, detect_charuco


class CharucoTests(unittest.TestCase):
    def test_generated_board_is_detected(self):
        spec = BoardSpec(
            dictionary="DICT_5X5_1000",
            squares_x=12,
            squares_y=9,
            square_length_m=0.015,
            marker_length_m=0.01125,
            minimum_corners=16,
            confirmed=True,
        )
        image = create_board(spec).generateImage((1200, 900), marginSize=30)
        bgr = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        observation = detect_charuco(bgr, spec)
        self.assertIsNotNone(observation)
        self.assertGreaterEqual(observation.corner_count, 16)


if __name__ == "__main__":
    unittest.main()
