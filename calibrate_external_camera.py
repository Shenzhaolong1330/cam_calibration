#!/usr/bin/env python3
"""Calibrate an external RealSense camera against a robot base using AprilTag."""

from __future__ import annotations

import argparse
import json
import re
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import requests

from cam_calibration.transforms import (
    average_transforms,
    invert_transform,
    load_transform_json,
    make_transform,
    to_serializable_result,
    transform_from_xyz_quat_xyzw,
)

try:
    import pyrealsense2 as rs
except ImportError as exc:  # pragma: no cover - import guard for clearer runtime errors
    rs = None
    RS_IMPORT_ERROR = exc
else:
    RS_IMPORT_ERROR = None

try:
    from pupil_apriltags import Detector
except ImportError as exc:  # pragma: no cover - import guard for clearer runtime errors
    Detector = None
    APRILTAG_IMPORT_ERROR = exc
else:
    APRILTAG_IMPORT_ERROR = None


WINDOW_NAME = "external camera calibration"


DEFAULT_CONFIG = {
    "flask_url": None,
    "pose_endpoint": "/getpos",
    "robot_pose_timeout": 3.0,
    "tag_size": None,
    "tag_id": None,
    "marker_backend": "auto",
    "tag_family": "tag16h5 tag25h9 tag36h10 tag36h11",
    "aruco_dictionary": "auto",
    "min_marker_perimeter_px": 80.0,
    "max_pose_error_px": 8.0,
    "stable_required_frames": 5,
    "disable_pose_stability_gate": False,
    "max_missing_detections": 5,
    "max_translation_jump_m": 0.03,
    "max_rotation_jump_deg": 20.0,
    "ee_to_tag": None,
    "samples": 30,
    "sample_period": 0.2,
    "serial": None,
    "width": 1280,
    "height": 720,
    "fps": 30,
    "warmup_frames": 30,
    "frame_timeout_ms": 10000,
    "max_frame_timeouts": 20,
    "results_dir": "results",
    "output": "external_camera_in_base.json",
    "append_timestamp_to_output": True,
    "save_sample_images": True,
    "sample_image_mode": "overlay",
    "debug_view": False,
    "view_only": False,
    "capture_mode": "auto",
    "console_period": 0.5,
    "detector_quad_decimate": 1.0,
    "detector_quad_sigma": 0.0,
    "detector_refine_edges": True,
    "detector_decode_sharpening": 0.25,
    "suppress_detector_warnings": True,
    "snapshot_dir": "debug_frames",
}


def load_config(path: str | None) -> dict[str, Any]:
    if not path:
        return {}
    config_path = Path(path)
    if not config_path.exists():
        raise FileNotFoundError(f"Config file does not exist: {config_path}")
    if config_path.suffix.lower() == ".json":
        data = json.loads(config_path.read_text(encoding="utf-8"))
    else:
        try:
            import yaml
        except ImportError as exc:
            raise RuntimeError(
                "PyYAML is required to read YAML config files. Install it with "
                "'conda env update -f environment.yml --prune' or 'pip install PyYAML'."
            ) from exc
        data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ValueError(f"Config file must contain a mapping/object: {config_path}")
    unknown = set(data) - set(DEFAULT_CONFIG)
    if unknown:
        raise ValueError(f"Unknown config keys in {config_path}: {', '.join(sorted(unknown))}")
    return data


def parse_args() -> argparse.Namespace:
    config_parser = argparse.ArgumentParser(add_help=False)
    config_parser.add_argument("--config", default="config/default.yaml", help="YAML or JSON config file")
    config_args, remaining = config_parser.parse_known_args()
    defaults = {**DEFAULT_CONFIG, **load_config(config_args.config)}

    parser = argparse.ArgumentParser(
        description=(
            "Estimate T_base_external_camera from robot EE pose and an AprilTag/ArUco "
            "marker mounted on or near the EE."
        ),
        parents=[config_parser],
    )
    parser.set_defaults(**defaults, config=config_args.config)
    parser.add_argument("--flask-url", help="Robot pose HTTP server base URL, for example http://192.168.1.10:5000")
    parser.add_argument("--pose-endpoint", help="Endpoint returning xyz and xyzw quaternion")
    parser.add_argument("--robot-pose-timeout", type=float, help="Timeout in seconds for the robot pose HTTP request")
    parser.add_argument("--tag-size", type=float, help="AprilTag side length in meters")
    parser.add_argument("--tag-id", type=int, help="Use only this AprilTag id")
    parser.add_argument("--marker-backend", choices=("auto", "apriltag", "aruco"), help="Marker detector backend")
    parser.add_argument("--tag-family", help="AprilTag family used by pupil-apriltags")
    parser.add_argument("--aruco-dictionary", help="ArUco dictionary name, or auto")
    parser.add_argument("--min-marker-perimeter-px", type=float, help="Reject markers with smaller image perimeter")
    parser.add_argument("--max-pose-error-px", type=float, help="Reject markers with larger reprojection/pose error")
    parser.add_argument("--stable-required-frames", type=int, help="Consecutive stable detections required before sampling")
    parser.add_argument(
        "--disable-pose-stability-gate",
        action=argparse.BooleanOptionalAction,
        help="Only require a marker to be detected, without comparing pose jumps",
    )
    parser.add_argument("--max-missing-detections", type=int, help="Keep stability through this many missed frames")
    parser.add_argument("--max-translation-jump-m", type=float, help="Reject stability when marker translation jumps more than this")
    parser.add_argument("--max-rotation-jump-deg", type=float, help="Reject stability when marker rotation jumps more than this")
    parser.add_argument("--ee-to-tag", help="JSON file containing T_ee_tag as matrix or xyz+quat_xyzw")
    parser.add_argument("--samples", type=int, help="Number of valid samples to average")
    parser.add_argument("--sample-period", type=float, help="Seconds between accepted samples")
    parser.add_argument("--serial", help="RealSense serial number for the external camera")
    parser.add_argument("--width", type=int)
    parser.add_argument("--height", type=int)
    parser.add_argument("--fps", type=int)
    parser.add_argument("--warmup-frames", type=int)
    parser.add_argument("--frame-timeout-ms", type=int, help="RealSense frame wait timeout in milliseconds")
    parser.add_argument("--max-frame-timeouts", type=int, help="Maximum consecutive frame timeouts before failing")
    parser.add_argument("--results-dir", help="Directory where calibration run folders are created")
    parser.add_argument("--output", help="Where to write calibration result")
    parser.add_argument(
        "--append-timestamp-to-output",
        action=argparse.BooleanOptionalAction,
        help="Append a timestamp to the output filename so repeated runs do not overwrite previous results",
    )
    parser.add_argument("--save-sample-images", action=argparse.BooleanOptionalAction, help="Save image frames for accepted samples")
    parser.add_argument(
        "--sample-image-mode",
        choices=("overlay", "raw", "both"),
        help="Save accepted sample images as overlay, raw, or both",
    )
    parser.add_argument("--debug-view", action=argparse.BooleanOptionalAction, help="Show live detection overlay")
    parser.add_argument(
        "--view-only",
        action=argparse.BooleanOptionalAction,
        help="Only show live marker pose, do not call the robot pose provider or save calibration",
    )
    parser.add_argument(
        "--capture-mode",
        choices=("auto", "manual"),
        help="auto samples by time; manual samples when pressing space in the video window",
    )
    parser.add_argument("--console-period", type=float, help="Seconds between live pose prints")
    parser.add_argument("--detector-quad-decimate", type=float, help="AprilTag detector quad_decimate")
    parser.add_argument("--detector-quad-sigma", type=float, help="AprilTag detector quad_sigma")
    parser.add_argument("--detector-refine-edges", action=argparse.BooleanOptionalAction, help="AprilTag refine_edges")
    parser.add_argument("--detector-decode-sharpening", type=float, help="AprilTag decode_sharpening")
    parser.add_argument(
        "--suppress-detector-warnings",
        action=argparse.BooleanOptionalAction,
        help="Suppress noisy native detector warnings printed to stderr",
    )
    parser.add_argument("--snapshot-dir", help="Directory for frames saved by pressing s")
    return parser.parse_args(remaining)


def normalize_base_url(url: str) -> str:
    return url.rstrip("/")


def robot_pose_url(flask_url: str, endpoint: str) -> str:
    if not endpoint.startswith("/"):
        endpoint = "/" + endpoint
    return normalize_base_url(flask_url) + endpoint


def extract_pose_from_json(data: Any) -> tuple[list[float], list[float]]:
    if isinstance(data, dict):
        if "xyz" in data and "quat_xyzw" in data:
            return list(data["xyz"]), list(data["quat_xyzw"])
        if "translation" in data and "quaternion" in data:
            return list(data["translation"]), list(data["quaternion"])
        if "position" in data and "orientation" in data:
            pos = data["position"]
            ori = data["orientation"]
            xyz = [pos[k] for k in ("x", "y", "z")] if isinstance(pos, dict) else list(pos)
            if isinstance(ori, dict):
                quat = [ori[k] for k in ("x", "y", "z", "w")]
            else:
                quat = list(ori)
            return xyz, quat
        if all(k in data for k in ("x", "y", "z", "qx", "qy", "qz", "qw")):
            return [data["x"], data["y"], data["z"]], [data["qx"], data["qy"], data["qz"], data["qw"]]
        if "pose" in data:
            return extract_pose_from_json(data["pose"])

    if isinstance(data, (list, tuple)) and len(data) >= 7:
        values = [float(v) for v in data[:7]]
        return values[:3], values[3:7]

    raise ValueError(f"Could not parse pose JSON shape: {data!r}")


def fetch_robot_pose(flask_url: str, endpoint: str, timeout: float) -> np.ndarray:
    url = robot_pose_url(flask_url, endpoint)
    response = requests.post(url, timeout=timeout)
    response.raise_for_status()

    try:
        xyz, quat = extract_pose_from_json(response.json())
    except ValueError:
        numbers = [float(x) for x in re.findall(r"[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", response.text)]
        if len(numbers) < 7:
            raise ValueError(f"Could not parse robot pose from {url}: {response.text}") from None
        xyz, quat = numbers[:3], numbers[3:7]

    return transform_from_xyz_quat_xyzw(xyz, quat)


class RealSenseColorStream:
    def __init__(self, serial: str | None, width: int, height: int, fps: int, frame_timeout_ms: int) -> None:
        if rs is None:
            raise RuntimeError(
                "pyrealsense2 is not installed or cannot be imported. "
                f"Original error: {RS_IMPORT_ERROR}"
            )
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.frame_timeout_ms = frame_timeout_ms
        self.started = False
        if serial:
            self.config.enable_device(serial)
        self.config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)

    def __enter__(self) -> "RealSenseColorStream":
        profile = self.pipeline.start(self.config)
        self.started = True
        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_profile.get_intrinsics()
        self.camera_params = (intr.fx, intr.fy, intr.ppx, intr.ppy)
        device = profile.get_device()
        print(
            "Started RealSense "
            f"name={device.get_info(rs.camera_info.name)} "
            f"serial={device.get_info(rs.camera_info.serial_number)} "
            f"color={color_profile.width()}x{color_profile.height()}@{color_profile.fps()}"
        )
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.stop()

    def stop(self) -> None:
        if not self.started:
            return
        try:
            self.pipeline.stop()
        except RuntimeError as exc:
            print(f"Warning: RealSense pipeline stop failed: {exc}")
        finally:
            self.started = False

    def read(self) -> np.ndarray | None:
        try:
            frames = self.pipeline.wait_for_frames(self.frame_timeout_ms)
        except RuntimeError as exc:
            if "Frame didn't arrive" in str(exc):
                return None
            raise
        color = frames.get_color_frame()
        if not color:
            return None
        return np.asanyarray(color.get_data())


def wait_for_color_frame(stream: RealSenseColorStream, max_timeouts: int, context: str) -> np.ndarray | None:
    consecutive_timeouts = 0
    while True:
        frame = stream.read()
        if frame is not None:
            return frame
        consecutive_timeouts += 1
        print(f"Waiting for RealSense color frame during {context} ({consecutive_timeouts}/{max_timeouts})...")
        if consecutive_timeouts >= max_timeouts:
            return None


@dataclass
class MarkerDetection:
    tag_id: int
    corners: np.ndarray
    center: np.ndarray
    pose_R: np.ndarray
    pose_t: np.ndarray
    pose_err: float
    backend: str
    dictionary: str


@dataclass
class UserInputState:
    capture_requested: bool = False


def make_mouse_callback(input_state: UserInputState):
    def on_mouse(event: int, x: int, y: int, flags: int, param: Any) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            input_state.capture_requested = True
            print("Capture requested by mouse click.")

    return on_mouse


ARUCO_DICTIONARIES = [
    "DICT_4X4_50",
    "DICT_4X4_100",
    "DICT_4X4_250",
    "DICT_4X4_1000",
    "DICT_5X5_50",
    "DICT_5X5_100",
    "DICT_5X5_250",
    "DICT_5X5_1000",
    "DICT_6X6_50",
    "DICT_6X6_100",
    "DICT_6X6_250",
    "DICT_6X6_1000",
    "DICT_7X7_50",
    "DICT_7X7_100",
    "DICT_7X7_250",
    "DICT_7X7_1000",
    "DICT_ARUCO_ORIGINAL",
]


class UnifiedMarkerDetector:
    def __init__(
        self,
        backend: str,
        tag_family: str,
        aruco_dictionary: str,
        quad_decimate: float,
        quad_sigma: float,
        refine_edges: bool,
        decode_sharpening: float,
        min_marker_perimeter_px: float,
        max_pose_error_px: float,
        suppress_detector_warnings: bool,
    ) -> None:
        self.backend = backend
        self.tag_family = tag_family
        self.aruco_dictionary = aruco_dictionary
        self.min_marker_perimeter_px = min_marker_perimeter_px
        self.max_pose_error_px = max_pose_error_px
        self.suppress_detector_warnings = suppress_detector_warnings
        self.apriltag_detector = None
        self.aruco_dictionaries = []

        if backend == "apriltag" or (backend == "auto" and Detector is not None):
            self.apriltag_detector = create_apriltag_detector(
                tag_family,
                quad_decimate,
                quad_sigma,
                refine_edges,
                decode_sharpening,
            )
        elif backend == "auto":
            print(f"Warning: AprilTag detector unavailable, skipping AprilTag. Original error: {APRILTAG_IMPORT_ERROR}")

        if backend == "aruco" or (backend == "auto" and hasattr(cv2, "aruco")):
            self.aruco_dictionaries = create_aruco_dictionaries(aruco_dictionary)
        elif backend == "auto":
            print("Warning: OpenCV ArUco module unavailable, skipping ArUco.")

        if self.apriltag_detector is None and not self.aruco_dictionaries:
            raise RuntimeError("No marker detector backend is available. Install pupil-apriltags and/or opencv-contrib-python.")

    def detect(
        self,
        color_image: np.ndarray,
        camera_params: tuple[float, float, float, float],
        marker_size: float,
        marker_id: int | None,
    ) -> tuple[np.ndarray | None, MarkerDetection | None, list[MarkerDetection]]:
        gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
        detections: list[MarkerDetection] = []

        if self.apriltag_detector is not None:
            detections.extend(
                detect_apriltags(
                    self.apriltag_detector,
                    gray,
                    camera_params,
                    marker_size,
                    self.suppress_detector_warnings,
                )
            )
        if self.aruco_dictionaries:
            detections.extend(detect_arucos(gray, camera_params, marker_size, self.aruco_dictionaries))
        detections = filter_detections(detections, self.min_marker_perimeter_px, self.max_pose_error_px)

        matching_detections = detections
        if marker_id is not None:
            matching_detections = [d for d in detections if d.tag_id == marker_id]
        if not matching_detections:
            return None, None, detections

        detection = min(matching_detections, key=lambda d: d.pose_err)
        t_cam_marker = make_transform(detection.pose_R, np.ravel(detection.pose_t))
        return t_cam_marker, detection, detections


def create_apriltag_detector(
    tag_family: str,
    quad_decimate: float,
    quad_sigma: float,
    refine_edges: bool,
    decode_sharpening: float,
) -> Any:
    if Detector is None:
        raise RuntimeError(
            "pupil-apriltags is not installed or cannot be imported. "
            f"Original error: {APRILTAG_IMPORT_ERROR}"
        )
    return Detector(
        families=tag_family,
        nthreads=4,
        quad_decimate=quad_decimate,
        quad_sigma=quad_sigma,
        refine_edges=refine_edges,
        decode_sharpening=decode_sharpening,
        debug=False,
    )


def create_aruco_dictionaries(aruco_dictionary: str) -> list[tuple[str, Any]]:
    if not hasattr(cv2, "aruco"):
        raise RuntimeError(
            "OpenCV ArUco module is not available. Install opencv-contrib-python, "
            "or update the conda environment from environment.yml."
        )

    names = ARUCO_DICTIONARIES if aruco_dictionary == "auto" else [aruco_dictionary]
    dictionaries = []
    for name in names:
        if not hasattr(cv2.aruco, name):
            raise ValueError(f"Unknown ArUco dictionary: {name}")
        dictionaries.append((name, cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))))
    return dictionaries


def estimate_pose_from_corners(
    corners: np.ndarray,
    camera_params: tuple[float, float, float, float],
    marker_size: float,
) -> tuple[np.ndarray, np.ndarray, float]:
    half = marker_size / 2.0
    object_points = np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float32,
    )
    image_points = np.asarray(corners, dtype=np.float32)
    fx, fy, cx, cy = camera_params
    camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)
    distortion = np.zeros((4, 1), dtype=float)
    ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, distortion)
    if not ok:
        raise RuntimeError("solvePnP failed for detected marker")
    rotation, _ = cv2.Rodrigues(rvec)
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, distortion)
    error = float(np.mean(np.linalg.norm(projected.reshape(-1, 2) - image_points, axis=1)))
    return rotation, tvec.reshape(3), error


def marker_perimeter(corners: np.ndarray) -> float:
    points = np.asarray(corners, dtype=float).reshape(4, 2)
    return float(sum(np.linalg.norm(points[(idx + 1) % 4] - points[idx]) for idx in range(4)))


def rotation_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    delta = a[:3, :3].T @ b[:3, :3]
    value = (np.trace(delta) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(value, -1.0, 1.0))))


def pose_stability_status(
    previous_detection: MarkerDetection | None,
    previous_transform: np.ndarray | None,
    detection: MarkerDetection | None,
    transform: np.ndarray | None,
    max_translation_jump_m: float,
    max_rotation_jump_deg: float,
) -> tuple[bool, str]:
    if detection is None or transform is None:
        return False, "no detection"
    if previous_detection is None or previous_transform is None:
        return True, "first detection"
    if detection.backend != previous_detection.backend or detection.tag_id != previous_detection.tag_id:
        return False, f"target changed {previous_detection.backend}:{previous_detection.tag_id}->{detection.backend}:{detection.tag_id}"

    translation_jump = np.linalg.norm(transform[:3, 3] - previous_transform[:3, 3])
    rotation_jump = rotation_angle_deg(previous_transform, transform)
    if translation_jump > max_translation_jump_m:
        return False, f"translation jump {translation_jump:.4f}m"
    if rotation_jump > max_rotation_jump_deg:
        return False, f"rotation jump {rotation_jump:.1f}deg"
    return True, f"ok dt={translation_jump:.4f}m dr={rotation_jump:.1f}deg"


def filter_detections(
    detections: list[MarkerDetection],
    min_perimeter_px: float,
    max_pose_error_px: float,
) -> list[MarkerDetection]:
    return [
        detection
        for detection in detections
        if marker_perimeter(detection.corners) >= min_perimeter_px and detection.pose_err <= max_pose_error_px
    ]


def detect_apriltags(
    detector: Any,
    gray: np.ndarray,
    camera_params: tuple[float, float, float, float],
    marker_size: float,
    suppress_warnings: bool,
) -> list[MarkerDetection]:
    detections = detector.detect(
        gray,
        estimate_tag_pose=True,
        camera_params=camera_params,
        tag_size=marker_size,
    )
    return [
        MarkerDetection(
            tag_id=int(d.tag_id),
            corners=np.asarray(d.corners, dtype=float),
            center=np.asarray(d.center, dtype=float),
            pose_R=np.asarray(d.pose_R, dtype=float),
            pose_t=np.ravel(d.pose_t).astype(float),
            pose_err=float(getattr(d, "pose_err", 0.0)),
            backend="apriltag",
            dictionary="apriltag",
        )
        for d in detections
    ]


def detect_arucos(
    gray: np.ndarray,
    camera_params: tuple[float, float, float, float],
    marker_size: float,
    dictionaries: list[tuple[str, Any]],
) -> list[MarkerDetection]:
    all_detections: list[MarkerDetection] = []
    parameters = cv2.aruco.DetectorParameters()
    for dictionary_name, dictionary in dictionaries:
        if hasattr(cv2.aruco, "ArucoDetector"):
            detector = cv2.aruco.ArucoDetector(dictionary, parameters)
            corners_list, ids, _ = detector.detectMarkers(gray)
        else:
            corners_list, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
        if ids is None:
            continue
        for corners, marker_id in zip(corners_list, ids.flatten()):
            marker_corners = np.asarray(corners, dtype=float).reshape(4, 2)
            rotation, translation, error = estimate_pose_from_corners(marker_corners, camera_params, marker_size)
            all_detections.append(
                MarkerDetection(
                    tag_id=int(marker_id),
                    corners=marker_corners,
                    center=np.mean(marker_corners, axis=0),
                    pose_R=rotation,
                    pose_t=translation,
                    pose_err=error,
                    backend="aruco",
                    dictionary=dictionary_name,
                )
            )
    return all_detections


def format_xyz(transform: np.ndarray | None) -> str:
    if transform is None:
        return "not available"
    xyz = transform[:3, 3]
    return f"x={xyz[0]: .4f}  y={xyz[1]: .4f}  z={xyz[2]: .4f} m"


def save_debug_frame(image: np.ndarray, snapshot_dir: str) -> Path:
    output_dir = Path(snapshot_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    path = output_dir / f"frame_{timestamp}_{time.time_ns() % 1_000_000_000:09d}.png"
    cv2.imwrite(str(path), image)
    return path


def make_run_paths(results_dir: str | Path, output_filename: str | Path, append_timestamp: bool) -> tuple[Path, Path]:
    output = Path(output_filename)
    run_name = output.stem
    if append_timestamp:
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        run_name = f"{run_name}_{timestamp}"
    run_dir = Path(results_dir) / run_name
    return run_dir, run_dir / output.name


def write_config_snapshot(args: argparse.Namespace, run_dir: Path) -> Path:
    path = run_dir / "config_used.json"
    data = vars(args).copy()
    path.write_text(json.dumps(data, indent=2, default=str), encoding="utf-8")
    return path


def timestamped_output_path(path: str | Path, append_timestamp: bool) -> Path:
    output = Path(path)
    if not append_timestamp:
        return output
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    return output.with_name(f"{output.stem}_{timestamp}{output.suffix}")


def save_sample_images(
    raw_image: np.ndarray,
    overlay_image: np.ndarray,
    run_dir: Path,
    sample_index: int,
    mode: str,
) -> dict[str, str]:
    directory = run_dir / "images"
    directory.mkdir(parents=True, exist_ok=True)
    paths: dict[str, str] = {}
    if mode in ("overlay", "both"):
        overlay_path = directory / f"sample_{sample_index:03d}_overlay.png"
        cv2.imwrite(str(overlay_path), overlay_image)
        paths["overlay"] = str(overlay_path)
    if mode in ("raw", "both"):
        raw_path = directory / f"sample_{sample_index:03d}_raw.png"
        cv2.imwrite(str(raw_path), raw_image)
        paths["raw"] = str(raw_path)
    return paths


def is_capture_key(key: int) -> bool:
    return key in (ord(" "), ord("c"), ord("C"), 10, 13)


def draw_text_panel(image: np.ndarray, lines: list[str]) -> None:
    line_height = 25
    panel_width = min(image.shape[1] - 20, 720)
    panel_height = 18 + line_height * len(lines)
    panel = image.copy()
    cv2.rectangle(panel, (10, 10), (10 + panel_width, 10 + panel_height), (20, 20, 20), -1)
    cv2.addWeighted(panel, 0.62, image, 0.38, 0.0, image)
    for idx, line in enumerate(lines):
        cv2.putText(
            image,
            line,
            (24, 42 + idx * line_height),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (245, 245, 245),
            1,
            cv2.LINE_AA,
        )


def draw_tag_axis_labels(
    image: np.ndarray,
    t_cam_tag: np.ndarray,
    camera_params: tuple[float, float, float, float],
    tag_size: float,
) -> None:
    fx, fy, cx, cy = camera_params
    camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)
    distortion = np.zeros((4, 1), dtype=float)
    rvec, _ = cv2.Rodrigues(t_cam_tag[:3, :3])
    tvec = t_cam_tag[:3, 3].reshape(3, 1)
    axis_length = max(tag_size * 0.75, 0.03)
    points_3d = np.array(
        [
            [axis_length, 0.0, 0.0],
            [0.0, axis_length, 0.0],
            [0.0, 0.0, axis_length],
        ],
        dtype=float,
    )
    points_2d, _ = cv2.projectPoints(points_3d, rvec, tvec, camera_matrix, distortion)
    labels = [
        ("+X_tag", (0, 0, 255)),
        ("+Y_tag", (0, 255, 0)),
        ("+Z_tag", (255, 0, 0)),
    ]
    for point, (label, color) in zip(points_2d.reshape(-1, 2), labels):
        cv2.putText(
            image,
            label,
            tuple(np.asarray(point, dtype=int)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )


def draw_detection(
    image: np.ndarray,
    detection: Any,
    all_detections: list[Any],
    t_cam_tag: np.ndarray | None,
    latest_t_base_cam: np.ndarray | None,
    camera_params: tuple[float, float, float, float],
    tag_size: float,
    accepted: int,
    target: int,
    capture_mode: str,
    view_only: bool,
    stable_count: int,
    stable_required_frames: int,
) -> np.ndarray:
    overlay = image.copy()
    for ignored in all_detections:
        if detection is not None and ignored.tag_id == detection.tag_id and ignored.backend == detection.backend:
            continue
        corners = np.asarray(ignored.corners, dtype=int)
        for idx in range(4):
            cv2.line(overlay, tuple(corners[idx]), tuple(corners[(idx + 1) % 4]), (0, 220, 255), 1)
        center = tuple(np.asarray(ignored.center, dtype=int))
        cv2.putText(
            overlay,
            f"ignored {ignored.backend}:{ignored.tag_id}",
            (center[0] + 8, center[1] + 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 220, 255),
            2,
            cv2.LINE_AA,
        )

    if detection is not None:
        corners = np.asarray(detection.corners, dtype=int)
        for idx in range(4):
            cv2.line(overlay, tuple(corners[idx]), tuple(corners[(idx + 1) % 4]), (0, 255, 0), 2)
        center = tuple(np.asarray(detection.center, dtype=int))
        cv2.circle(overlay, center, 4, (0, 0, 255), -1)
        cv2.putText(
            overlay,
            f"{detection.backend}:{detection.tag_id} err={detection.pose_err:.4f}",
            (center[0] + 8, center[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )

        if t_cam_tag is not None:
            fx, fy, cx, cy = camera_params
            camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)
            distortion = np.zeros((4, 1), dtype=float)
            rvec, _ = cv2.Rodrigues(t_cam_tag[:3, :3])
            tvec = t_cam_tag[:3, 3].reshape(3, 1)
            axis_length = max(tag_size * 0.6, 0.02)
            cv2.drawFrameAxes(overlay, camera_matrix, distortion, rvec, tvec, axis_length, 2)
            draw_tag_axis_labels(overlay, t_cam_tag, camera_params, tag_size)

    tag_status = "not detected"
    pose_error = "n/a"
    if detection is not None:
        tag_status = f"{detection.backend}:{detection.tag_id}"
        pose_error = f"{detection.pose_err:.5f}"
    elif all_detections:
        seen_ids = ", ".join(f"{d.backend}:{d.tag_id}" for d in all_detections)
        tag_status = f"no target match | seen ids: {seen_ids}"

    if view_only:
        sample_line = "view only | s: save frame | q/esc: quit"
    elif capture_mode == "manual":
        sample_line = f"samples {accepted}/{target} | click/space/c/enter: sample | s: save | q/esc: quit"
    else:
        sample_line = f"samples {accepted}/{target} | auto sampling | s: save | q/esc: quit"

    draw_text_panel(
        overlay,
        [
            f"target: {tag_status} | detected: {len(all_detections)} | pose_err: {pose_error}",
            f"T_camera_marker: {format_xyz(t_cam_tag)}",
            f"stability: {min(stable_count, stable_required_frames)}/{stable_required_frames}",
            f"latest T_base_camera: {format_xyz(latest_t_base_cam)}",
            sample_line,
        ],
    )
    return overlay


def main() -> int:
    args = parse_args()
    if args.suppress_detector_warnings and hasattr(cv2, "setLogLevel"):
        try:
            cv2.setLogLevel(0)
        except Exception:
            pass
    if args.tag_size is None:
        raise ValueError("--tag-size or tag_size in config is required")
    if not args.view_only and not args.flask_url:
        raise ValueError("--flask-url is required unless --view-only is used")

    run_dir, output = make_run_paths(args.results_dir, args.output, args.append_timestamp_to_output)
    if not args.view_only:
        run_dir.mkdir(parents=True, exist_ok=True)
        write_config_snapshot(args, run_dir)
    t_ee_tag = load_transform_json(args.ee_to_tag) if args.ee_to_tag else np.eye(4, dtype=float)
    detector = UnifiedMarkerDetector(
        args.marker_backend,
        args.tag_family,
        args.aruco_dictionary,
        args.detector_quad_decimate,
        args.detector_quad_sigma,
        args.detector_refine_edges,
        args.detector_decode_sharpening,
        args.min_marker_perimeter_px,
        args.max_pose_error_px,
        args.suppress_detector_warnings,
    )
    print(
        "Marker detector "
        f"backend={args.marker_backend} "
        f"apriltag_families='{args.tag_family}' "
        f"aruco_dictionary={args.aruco_dictionary} "
        f"quad_decimate={args.detector_quad_decimate} "
        f"quad_sigma={args.detector_quad_sigma} "
        f"refine_edges={args.detector_refine_edges} "
        f"decode_sharpening={args.detector_decode_sharpening} "
        f"min_perimeter_px={args.min_marker_perimeter_px} "
        f"max_pose_error_px={args.max_pose_error_px} "
        f"suppress_warnings={args.suppress_detector_warnings}"
    )
    samples: list[np.ndarray] = []
    sample_records: list[dict[str, Any]] = []
    latest_t_base_cam: np.ndarray | None = None
    show_view = args.debug_view or args.view_only or args.capture_mode == "manual"
    input_state = UserInputState()
    previous_detection: MarkerDetection | None = None
    previous_t_cam_marker: np.ndarray | None = None
    stable_count = 0
    missing_count = 0

    stream = RealSenseColorStream(args.serial, args.width, args.height, args.fps, args.frame_timeout_ms)
    interrupted = False
    try:
        with stream:
            if show_view:
                cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
                cv2.setMouseCallback(WINDOW_NAME, make_mouse_callback(input_state))
            print("Warming up RealSense...")
            for _ in range(args.warmup_frames):
                frame = wait_for_color_frame(stream, args.max_frame_timeouts, "warmup")
                if frame is None:
                    raise RuntimeError(
                        "No RealSense color frames arrived. Try lowering width/height/fps, "
                        "checking the serial number, or reconnecting the camera."
                    )

            if args.view_only:
                print("Showing live AprilTag pose. Press q, esc, or Ctrl+C to exit.")
            else:
                print("Collecting calibration samples. Keep the tag visible and move only between samples if needed.")
            last_sample_time = 0.0
            last_console_time = 0.0
            overlay: np.ndarray | None = None
            while args.view_only or len(samples) < args.samples:
                frame = wait_for_color_frame(stream, args.max_frame_timeouts, "capture")
                if frame is None:
                    raise RuntimeError(
                        "RealSense stopped delivering color frames. Try 640x480@30, "
                        "check USB bandwidth/power, or close other RealSense viewers."
                    )

                t_cam_tag, detection, all_detections = detector.detect(
                    frame,
                    stream.camera_params,
                    args.tag_size,
                    args.tag_id,
                )

                if detection is None:
                    missing_count += 1
                    stability_reason = f"missed detection {missing_count}/{args.max_missing_detections}"
                    if missing_count > args.max_missing_detections:
                        stable_count = 0
                        previous_detection = None
                        previous_t_cam_marker = None
                    now = time.monotonic()
                    if now - last_console_time >= args.console_period:
                        if all_detections:
                            ids = ", ".join(f"{d.backend}:{d.tag_id}" for d in all_detections)
                            print(f"Detected markers, but no target match. seen ids: {ids}")
                        else:
                            print("Detected markers: 0")
                        if stable_count:
                            print(f"Keeping stability: {stable_count}/{args.stable_required_frames} ({stability_reason})")
                        last_console_time = now

                    key = -1
                    if show_view:
                        overlay = draw_detection(
                            frame,
                            detection,
                            all_detections,
                            t_cam_tag,
                            latest_t_base_cam,
                            stream.camera_params,
                            args.tag_size,
                            len(samples),
                            args.samples,
                            args.capture_mode,
                            args.view_only,
                            stable_count,
                            args.stable_required_frames,
                        )
                        cv2.imshow(WINDOW_NAME, overlay)
                        key = cv2.waitKey(1) & 0xFF
                        if key in (27, ord("q")):
                            break
                        if key == ord("s"):
                            path = save_debug_frame(frame, args.snapshot_dir)
                            print(f"Saved debug frame: {path}")
                    if args.view_only:
                        continue
                    mouse_sample = args.capture_mode == "manual" and input_state.capture_requested
                    if mouse_sample:
                        input_state.capture_requested = False
                    if args.capture_mode == "manual" and (is_capture_key(key) or mouse_sample):
                        print("Skipped sample: no target marker is currently detected.")
                    continue

                missing_count = 0
                if args.disable_pose_stability_gate:
                    stable, stability_reason = True, "pose gate disabled"
                else:
                    stable, stability_reason = pose_stability_status(
                        previous_detection,
                        previous_t_cam_marker,
                        detection,
                        t_cam_tag,
                        args.max_translation_jump_m,
                        args.max_rotation_jump_deg,
                    )
                if stable:
                    stable_count += 1
                else:
                    stable_count = 1
                previous_detection = detection
                previous_t_cam_marker = t_cam_tag

                now = time.monotonic()
                if now - last_console_time >= args.console_period:
                    if t_cam_tag is not None:
                        print(f"T_camera_marker ({detection.backend}:{detection.tag_id}) {format_xyz(t_cam_tag)}")
                    elif all_detections:
                        ids = ", ".join(f"{d.backend}:{d.tag_id}" for d in all_detections)
                        print(f"Detected markers, but no target match. seen ids: {ids}")
                    else:
                        print("Detected markers: 0")
                    if detection is not None and stable_count < args.stable_required_frames:
                        print(f"Stability reset/low: {stable_count}/{args.stable_required_frames} ({stability_reason})")
                    last_console_time = now

                key = -1
                overlay = None
                if show_view:
                    overlay = draw_detection(
                        frame,
                        detection,
                        all_detections,
                        t_cam_tag,
                        latest_t_base_cam,
                        stream.camera_params,
                        args.tag_size,
                        len(samples),
                        args.samples,
                        args.capture_mode,
                        args.view_only,
                        stable_count,
                        args.stable_required_frames,
                    )
                    cv2.imshow(WINDOW_NAME, overlay)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q")):
                        break
                    if key == ord("s"):
                        path = save_debug_frame(frame, args.snapshot_dir)
                        print(f"Saved debug frame: {path}")

                if args.view_only:
                    continue

                auto_sample = args.capture_mode == "auto" and now - last_sample_time >= args.sample_period
                mouse_sample = args.capture_mode == "manual" and input_state.capture_requested
                if mouse_sample:
                    input_state.capture_requested = False
                manual_sample = args.capture_mode == "manual" and (is_capture_key(key) or mouse_sample)
                stable_enough = stable_count >= args.stable_required_frames
                if t_cam_tag is not None and stable_enough and (auto_sample or manual_sample):
                    try:
                        t_base_ee = fetch_robot_pose(args.flask_url, args.pose_endpoint, args.robot_pose_timeout)
                    except requests.RequestException as exc:
                        print(f"Skipped sample: failed to fetch robot pose from HTTP provider ({exc}).")
                        last_sample_time = now
                        continue
                    except ValueError as exc:
                        print(f"Skipped sample: could not parse robot pose ({exc}).")
                        last_sample_time = now
                        continue
                    t_base_cam = t_base_ee @ t_ee_tag @ invert_transform(t_cam_tag)
                    samples.append(t_base_cam)
                    sample_index = len(samples)
                    image_paths: dict[str, str] = {}
                    if args.save_sample_images:
                        sample_overlay = overlay
                        if sample_overlay is None:
                            sample_overlay = draw_detection(
                                frame,
                                detection,
                                all_detections,
                                t_cam_tag,
                                latest_t_base_cam,
                                stream.camera_params,
                                args.tag_size,
                                len(samples),
                                args.samples,
                                args.capture_mode,
                                args.view_only,
                                stable_count,
                                args.stable_required_frames,
                            )
                        image_paths = save_sample_images(frame, sample_overlay, run_dir, sample_index, args.sample_image_mode)
                    sample_records.append(
                        {
                            "index": sample_index,
                            "marker": {
                                "backend": detection.backend,
                                "id": detection.tag_id,
                                "dictionary": detection.dictionary,
                                "pose_error": detection.pose_err,
                            },
                            "images": image_paths,
                            "t_camera_marker": to_serializable_result(t_cam_tag),
                            "t_base_external_camera": to_serializable_result(t_base_cam),
                        }
                    )
                    latest_t_base_cam = t_base_cam
                    last_sample_time = now
                    xyz = t_base_cam[:3, 3]
                    print(
                        f"[{len(samples):03d}/{args.samples}] "
                        f"T_base_camera xyz = {xyz[0]: .4f}, {xyz[1]: .4f}, {xyz[2]: .4f}"
                    )
                elif manual_sample and t_cam_tag is not None:
                    print(
                        f"Skipped sample: marker is not stable yet "
                        f"({stable_count}/{args.stable_required_frames})."
                    )
                elif manual_sample:
                    print("Skipped sample: no target marker is currently detected.")
    except KeyboardInterrupt:
        interrupted = True
        print("\nInterrupted by Ctrl+C. Releasing RealSense and closing windows...")
    finally:
        stream.stop()
        if show_view:
            cv2.destroyAllWindows()
            cv2.waitKey(1)

    if args.view_only:
        return 130 if interrupted else 0
    if interrupted:
        return 130

    if not samples:
        raise RuntimeError("No valid AprilTag samples collected")

    mean_transform = average_transforms(samples)
    result = {
        "description": "T_base_external_camera: transform from external camera frame to robot base frame",
        "sample_count": len(samples),
        "tag_size_m": args.tag_size,
        "tag_id": args.tag_id,
        "marker_backend": args.marker_backend,
        "run_dir": str(run_dir),
        "config_used": str(run_dir / "config_used.json"),
        "t_base_external_camera": to_serializable_result(mean_transform),
        "t_ee_tag_used": to_serializable_result(t_ee_tag),
        "samples": sample_records,
        "convention": {
            "robot_pose": "T_base_ee from robot pose HTTP endpoint, quaternion order xyzw",
            "marker_pose": "T_camera_marker from AprilTag or ArUco detection",
            "formula": "T_base_camera = T_base_ee * T_ee_tag * inverse(T_camera_marker)",
        },
    }

    output.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"Wrote {output}")
    print(json.dumps(result["t_base_external_camera"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
