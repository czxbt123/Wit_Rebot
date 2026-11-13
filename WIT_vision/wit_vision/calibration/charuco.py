"""ChArUco detection, pose estimation and color-intrinsic calibration."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

from ..camera import CameraIntrinsics
from ..geometry.transforms import make_transform


@dataclass(frozen=True)
class BoardSpec:
    dictionary: str
    squares_x: int
    squares_y: int
    square_length_m: float
    marker_length_m: float
    minimum_corners: int = 12
    confirmed: bool = False

    def __post_init__(self) -> None:
        if self.squares_x < 3 or self.squares_y < 3:
            raise ValueError("ChArUco board must contain at least 3x3 squares")
        if not 0 < self.marker_length_m < self.square_length_m:
            raise ValueError("marker length must be positive and smaller than a square")
        if self.minimum_corners < 4:
            raise ValueError("minimum_corners must be at least four")
        if not hasattr(cv2.aruco, self.dictionary):
            raise ValueError(f"unknown OpenCV ArUco dictionary: {self.dictionary}")

    def to_dict(self) -> dict:
        return {
            "dictionary": self.dictionary,
            "squares_x": self.squares_x,
            "squares_y": self.squares_y,
            "square_length_m": self.square_length_m,
            "marker_length_m": self.marker_length_m,
            "minimum_corners": self.minimum_corners,
            "confirmed": self.confirmed,
        }


@dataclass(frozen=True)
class CharucoObservation:
    corners: np.ndarray
    ids: np.ndarray
    marker_count: int
    camera_from_target: np.ndarray | None = None
    reprojection_error_px: float | None = None

    @property
    def corner_count(self) -> int:
        return int(self.ids.size)


def load_board_spec(path: str | Path) -> BoardSpec:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    board = data.get("board", data)
    if not isinstance(board, dict):
        raise ValueError("board configuration must be a YAML mapping")
    return BoardSpec(
        dictionary=str(board["dictionary"]),
        squares_x=int(board["squares_x"]),
        squares_y=int(board["squares_y"]),
        square_length_m=float(board["square_length_m"]),
        marker_length_m=float(board["marker_length_m"]),
        minimum_corners=int(board.get("minimum_corners", 12)),
        confirmed=bool(board.get("confirmed", False)),
    )


def create_board(spec: BoardSpec):
    dictionary_id = getattr(cv2.aruco, spec.dictionary)
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    return cv2.aruco.CharucoBoard(
        (spec.squares_x, spec.squares_y),
        spec.square_length_m,
        spec.marker_length_m,
        dictionary,
    )


def _detector(spec: BoardSpec):
    board = create_board(spec)
    charuco_parameters = cv2.aruco.CharucoParameters()
    detector_parameters = cv2.aruco.DetectorParameters()
    return board, cv2.aruco.CharucoDetector(
        board, charuco_parameters, detector_parameters
    )


def matched_points(
    spec: BoardSpec, corners: np.ndarray, ids: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    board = create_board(spec)
    object_points, image_points = board.matchImagePoints(
        np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2),
        np.asarray(ids, dtype=np.int32).reshape(-1, 1),
    )
    return (
        np.asarray(object_points, dtype=np.float32).reshape(-1, 3),
        np.asarray(image_points, dtype=np.float32).reshape(-1, 2),
    )


def detect_charuco(
    image_bgr: np.ndarray,
    spec: BoardSpec,
    intrinsics: CameraIntrinsics | None = None,
) -> CharucoObservation | None:
    if image_bgr is None or image_bgr.ndim not in (2, 3):
        raise ValueError("image must be a grayscale or BGR array")
    board, detector = _detector(spec)
    corners, ids, marker_corners, marker_ids = detector.detectBoard(image_bgr)
    if ids is None or corners is None or len(ids) < spec.minimum_corners:
        return None

    corners_array = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
    ids_array = np.asarray(ids, dtype=np.int32).reshape(-1)
    marker_count = 0 if marker_ids is None else int(len(marker_ids))
    if intrinsics is None:
        return CharucoObservation(corners_array, ids_array, marker_count)

    object_points, image_points = board.matchImagePoints(
        corners_array.reshape(-1, 1, 2), ids_array.reshape(-1, 1)
    )
    success, rvec, tvec = cv2.solvePnP(
        object_points,
        image_points,
        intrinsics.matrix,
        intrinsics.distortion_array,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not success:
        return CharucoObservation(corners_array, ids_array, marker_count)
    rvec, tvec = cv2.solvePnPRefineLM(
        object_points,
        image_points,
        intrinsics.matrix,
        intrinsics.distortion_array,
        rvec,
        tvec,
    )
    projected, _ = cv2.projectPoints(
        object_points,
        rvec,
        tvec,
        intrinsics.matrix,
        intrinsics.distortion_array,
    )
    residual = projected.reshape(-1, 2) - np.asarray(image_points).reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
    rotation, _ = cv2.Rodrigues(rvec)
    return CharucoObservation(
        corners_array,
        ids_array,
        marker_count,
        make_transform(rotation, np.asarray(tvec).reshape(3)),
        rms,
    )


def draw_charuco_observation(
    image_bgr: np.ndarray,
    observation: CharucoObservation | None,
) -> np.ndarray:
    output = image_bgr.copy()
    if observation is None:
        cv2.putText(
            output,
            "ChArUco: insufficient corners",
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 0, 255),
            2,
        )
        return output
    cv2.aruco.drawDetectedCornersCharuco(
        output,
        observation.corners.reshape(-1, 1, 2),
        observation.ids.reshape(-1, 1),
        (0, 255, 0),
    )
    suffix = f", reproj={observation.reprojection_error_px:.3f}px" if observation.reprojection_error_px is not None else ""
    cv2.putText(
        output,
        f"ChArUco corners={observation.corner_count}{suffix}",
        (20, 35),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 255, 0),
        2,
    )
    return output


def calibrate_color_intrinsics(
    observations: list[CharucoObservation],
    image_size: tuple[int, int],
    spec: BoardSpec,
) -> tuple[CameraIntrinsics, dict]:
    if len(observations) < 10:
        raise ValueError("at least ten ChArUco views are required")
    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    for observation in observations:
        if observation.corner_count < spec.minimum_corners:
            continue
        objects, images = matched_points(spec, observation.corners, observation.ids)
        object_points.append(objects)
        image_points.append(images)
    if len(object_points) < 10:
        raise ValueError("fewer than ten usable ChArUco views remain")

    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        object_points,
        image_points,
        image_size,
        None,
        None,
    )
    per_view = []
    for objects, images, rvec, tvec in zip(
        object_points, image_points, rvecs, tvecs
    ):
        projected, _ = cv2.projectPoints(objects, rvec, tvec, matrix, distortion)
        residual = projected.reshape(-1, 2) - images.reshape(-1, 2)
        per_view.append(float(np.sqrt(np.mean(np.sum(residual * residual, axis=1)))))
    intrinsics = CameraIntrinsics(
        width=int(image_size[0]),
        height=int(image_size[1]),
        fx=float(matrix[0, 0]),
        fy=float(matrix[1, 1]),
        cx=float(matrix[0, 2]),
        cy=float(matrix[1, 2]),
        distortion=tuple(float(value) for value in distortion.reshape(-1)),
    )
    return intrinsics, {
        "rms_reprojection_error_px": float(rms),
        "per_view_rms_px": per_view,
        "view_count": len(per_view),
        "maximum_view_rms_px": max(per_view),
    }
