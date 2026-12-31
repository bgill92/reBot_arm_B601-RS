"""Classical RGB-D blue-ball detector, 3-DOF sphere center fitter, and pose builder.

Pure Python (numpy, cv2, scipy) with zero ROS runtime dependency so it can be tested
offline against synthetic RGB-D renders and shared by ROS nodes cleanly.
"""

from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from rebot_arm_rs_perception.orbbec_rgbd import CameraIntrinsics, RgbdFrame


@dataclass
class PerceptionConfig:
    """Tunable parameters for classical HSV + RGB-D sphere detection."""

    hsv_h_min: int = 95
    hsv_h_max: int = 135
    hsv_s_min: int = 80
    hsv_s_max: int = 255
    hsv_v_min: int = 40
    hsv_v_max: int = 255

    morph_kernel_px: int = 5
    mask_erode_px: int = 3
    min_area_px: int = 150
    min_circularity: float = 0.45
    min_fill_ratio: float = 0.50

    min_depth_m: float = 0.25
    max_depth_m: float = 2.00
    min_depth_points: int = 20
    known_diameter_m: float | None = None
    min_radius_m: float = 0.012
    max_radius_m: float = 0.055
    max_fit_rms_m: float = 0.015

    roi_x_min: float = -0.05
    roi_x_max: float = 0.65
    roi_y_min: float = -0.50
    roi_y_max: float = 0.50
    roi_z_min: float = -0.01
    roi_z_max: float = 0.35

    filter_window: int = 5
    filter_jump_reset_m: float = 0.04
    filter_timeout_s: float = 0.5

    orientation_mode: str = "top_down"

    @classmethod
    def from_yaml(cls, path: Path | str) -> PerceptionConfig:
        raw = yaml.safe_load(Path(path).expanduser().read_text())
        if not isinstance(raw, dict):
            raise ValueError(f"Invalid perception config YAML: {path}")
        valid_fields = cls.__dataclass_fields__.keys()
        filtered = {k: v for k, v in raw.items() if k in valid_fields}
        return cls(**filtered)

    def to_yaml(self, path: Path | str) -> Path:
        out = Path(path).expanduser()
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(yaml.safe_dump(asdict(self), sort_keys=False))
        return out


@dataclass
class BallDetection:
    """Single-frame or smoothed 3D ball detection result."""

    center_cam: np.ndarray  # (3,) float64 in camera optical frame
    center_base: np.ndarray  # (3,) float64 in base_link
    pose_base: np.ndarray  # (4, 4) float64 SE(3) in base_link
    radius_m: float
    fit_rms_mm: float
    inlier_count: int
    circularity: float
    center_px: tuple[float, float]
    radius_px: float
    contour: np.ndarray
    timestamp: float


def load_extrinsics_transform(path: Path | str) -> tuple[np.ndarray, str, str]:
    """Load (T_base_cam, parent_frame, child_frame) from camera_extrinsics.yaml."""
    in_path = Path(path).expanduser()
    data = yaml.safe_load(in_path.read_text())
    if not isinstance(data, dict):
        raise ValueError(f"Invalid extrinsics YAML: {in_path}")
    if "translation_xyz" in data and "quaternion_xyzw" in data:
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = Rotation.from_quat(data["quaternion_xyzw"]).as_matrix()
        T[:3, 3] = np.asarray(data["translation_xyz"], dtype=np.float64)
    elif "matrix_4x4" in data:
        T = np.asarray(data["matrix_4x4"], dtype=np.float64)
        T[:3, :3] = Rotation.from_matrix(T[:3, :3]).as_matrix()
    else:
        raise ValueError(f"Missing transform fields in {in_path}")
    parent = str(data.get("parent_frame", "base_link"))
    child = str(data.get("child_frame", "gemini_color_optical_frame"))
    return T, parent, child


def build_ball_pose_se3(center_base: np.ndarray, orientation_mode: str = "top_down") -> np.ndarray:
    """Build 4x4 SE(3) pose in base_link at the ball center.

    - "top_down": +X_tcp points straight down (-Z_base) with radial yaw atan2(y, x)
      so the wrist aligns naturally with the arm plane (verified reachable by Pinocchio IK).
    - "identity": neutral identity orientation in base_link.
    """
    pos = np.asarray(center_base, dtype=np.float64).reshape(3)
    T = np.eye(4, dtype=np.float64)
    T[:3, 3] = pos

    mode = str(orientation_mode).strip().lower()
    if mode == "identity":
        return T
    if mode != "top_down":
        raise ValueError(f"Unsupported orientation_mode {orientation_mode!r}; use 'top_down' or 'identity'")

    yaw = float(np.arctan2(pos[1], pos[0])) if np.hypot(pos[0], pos[1]) > 1e-4 else 0.0
    cy, sy = float(np.cos(yaw)), float(np.sin(yaw))
    # Rz(yaw) @ Ry(+pi/2): col0 (+X_tcp) = [0, 0, -1], col1 (+Y_tcp) = [-sy, cy, 0], col2 (+Z_tcp) = [cy, sy, 0]
    T[:3, :3] = np.array(
        [
            [0.0, -sy, cy],
            [0.0, cy, sy],
            [-1.0, 0.0, 0.0],
        ],
        dtype=np.float64,
    )
    return T


def segment_blue_mask(rgb: np.ndarray, cfg: PerceptionConfig) -> np.ndarray:
    """Return cleaned uint8 binary mask (0/255) for blue regions in an RGB image."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    s_lo, s_hi = int(cfg.hsv_s_min), int(cfg.hsv_s_max)
    v_lo, v_hi = int(cfg.hsv_v_min), int(cfg.hsv_v_max)
    h_lo, h_hi = int(cfg.hsv_h_min), int(cfg.hsv_h_max)

    if h_lo <= h_hi:
        mask = cv2.inRange(hsv, np.array([h_lo, s_lo, v_lo], dtype=np.uint8), np.array([h_hi, s_hi, v_hi], dtype=np.uint8))
    else:
        m1 = cv2.inRange(hsv, np.array([h_lo, s_lo, v_lo], dtype=np.uint8), np.array([179, s_hi, v_hi], dtype=np.uint8))
        m2 = cv2.inRange(hsv, np.array([0, s_lo, v_lo], dtype=np.uint8), np.array([h_hi, s_hi, v_hi], dtype=np.uint8))
        mask = cv2.bitwise_or(m1, m2)

    k = max(3, int(cfg.morph_kernel_px) | 1)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def _in_workspace_roi(pt_base: np.ndarray, cfg: PerceptionConfig) -> bool:
    x, y, z = float(pt_base[0]), float(pt_base[1]), float(pt_base[2])
    return (
        cfg.roi_x_min <= x <= cfg.roi_x_max
        and cfg.roi_y_min <= y <= cfg.roi_y_max
        and cfg.roi_z_min <= z <= cfg.roi_z_max
    )


def _fit_sphere_center_cam(
    pts_cam: np.ndarray,
    uc: float,
    vc: float,
    r_px: float,
    intr: CameraIntrinsics,
    cfg: PerceptionConfig,
) -> tuple[np.ndarray, float, float, int] | None:
    """Estimate true 3D sphere center in camera optical frame from front-cap points."""
    z_vals = pts_cam[:, 2]
    z_med = float(np.median(z_vals))
    mad = float(np.median(np.abs(z_vals - z_med)))
    z_tol = max(0.06, 3.0 * 1.4826 * mad)
    inliers = pts_cam[np.abs(z_vals - z_med) <= z_tol]
    if len(inliers) < cfg.min_depth_points:
        return None

    ray = np.array([(uc - intr.cx) / intr.fx, (vc - intr.cy) / intr.fy, 1.0], dtype=np.float64)
    ray_unit = ray / float(np.linalg.norm(ray))

    # 10th percentile along viewing ray robustly tracks the front pole (d_center - ~0.95*R).
    proj = inliers @ ray_unit
    d_front = float(np.percentile(proj, 10))

    if cfg.known_diameter_m is not None and float(cfg.known_diameter_m) > 0.0:
        radius = 0.5 * float(cfg.known_diameter_m)
    else:
        f_eff = float(np.sqrt(intr.fx * intr.fy))
        tan_a = r_px / max(f_eff, 1e-6)
        sin_a = tan_a / float(np.sqrt(1.0 + tan_a * tan_a))
        sin_a = min(sin_a, 0.5)
        radius = d_front * sin_a / max(1.0 - sin_a, 1e-6)
        radius = float(np.clip(radius, cfg.min_radius_m, cfg.max_radius_m))

    c0 = ray_unit * (d_front + radius)

    def _residuals(c: np.ndarray) -> np.ndarray:
        return np.linalg.norm(inliers - c[None, :], axis=1) - radius

    def _jacobian(c: np.ndarray) -> np.ndarray:
        diff = c[None, :] - inliers
        dists = np.linalg.norm(diff, axis=1, keepdims=True)
        return diff / np.maximum(dists, 1e-9)

    sol = least_squares(
        _residuals,
        c0,
        jac=_jacobian,
        method="trf",
        loss="soft_l1",
        f_scale=0.004,
        max_nfev=30,
    )
    center_cam = np.asarray(sol.x, dtype=np.float64)
    res = np.linalg.norm(inliers - center_cam[None, :], axis=1) - radius
    fit_rms_m = float(np.sqrt(np.mean(res * res)))
    if not np.isfinite(fit_rms_m) or fit_rms_m > cfg.max_fit_rms_m:
        return None
    return center_cam, radius, fit_rms_m * 1000.0, int(len(inliers))


def detect_blue_ball(
    frame: RgbdFrame,
    T_base_cam: np.ndarray,
    cfg: PerceptionConfig | None = None,
) -> BallDetection | None:
    """Detect the blue squishy ball in an aligned RGB-D frame and return its 3D base_link pose."""
    cfg = cfg or PerceptionConfig()
    if frame.rgb.ndim != 3 or frame.rgb.shape[2] != 3:
        raise ValueError(f"Expected (H, W, 3) RGB image, got {frame.rgb.shape}")
    if frame.depth_m.shape[:2] != frame.rgb.shape[:2]:
        raise ValueError(f"Depth shape {frame.depth_m.shape} does not match RGB shape {frame.rgb.shape[:2]}")

    mask = segment_blue_mask(frame.rgb, cfg)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    intr = frame.intrinsics
    R_bc = np.asarray(T_base_cam[:3, :3], dtype=np.float64)
    t_bc = np.asarray(T_base_cam[:3, 3], dtype=np.float64)

    best_det: BallDetection | None = None
    best_score = -1.0

    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < cfg.min_area_px:
            continue
        perim = float(cv2.arcLength(cnt, True))
        if perim <= 1e-6:
            continue
        circularity = float(4.0 * np.pi * area / (perim * perim))
        if circularity < cfg.min_circularity:
            continue
        (enc_u, enc_v), r_enc = cv2.minEnclosingCircle(cnt)
        if r_enc <= 1.0:
            continue
        fill_ratio = area / float(np.pi * r_enc * r_enc)
        if fill_ratio < cfg.min_fill_ratio:
            continue

        moments = cv2.moments(cnt)
        if moments["m00"] > 1e-6:
            uc = float(moments["m10"] / moments["m00"])
            vc = float(moments["m01"] / moments["m00"])
        else:
            uc, vc = float(enc_u), float(enc_v)
        r_px = float(np.sqrt(area / np.pi))

        # Rasterize contour inside its tight bounding box to avoid full-frame allocations.
        bx, by, bw, bh = cv2.boundingRect(cnt)
        local_mask = np.zeros((bh, bw), dtype=np.uint8)
        cv2.drawContours(local_mask, [cnt - np.array([[[bx, by]]], dtype=cnt.dtype)], -1, 255, thickness=-1)

        depth_patch = frame.depth_m[by : by + bh, bx : bx + bw]
        valid_depth = np.isfinite(depth_patch) & (depth_patch >= cfg.min_depth_m) & (depth_patch <= cfg.max_depth_m)

        erode_px = max(0, int(cfg.mask_erode_px))
        if erode_px > 0 and bw > 2 * erode_px and bh > 2 * erode_px:
            ek = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * erode_px + 1, 2 * erode_px + 1))
            eroded = cv2.erode(local_mask, ek)
            sel = (eroded > 0) & valid_depth
            if int(np.sum(sel)) < cfg.min_depth_points:
                sel = (local_mask > 0) & valid_depth
        else:
            sel = (local_mask > 0) & valid_depth

        if int(np.sum(sel)) < cfg.min_depth_points:
            continue

        vv, uu = np.nonzero(sel)
        z = depth_patch[vv, uu].astype(np.float64)
        u_abs = (uu + bx).astype(np.float64)
        v_abs = (vv + by).astype(np.float64)
        pts_cam = np.column_stack(
            (
                (u_abs - intr.cx) * z / intr.fx,
                (v_abs - intr.cy) * z / intr.fy,
                z,
            )
        )

        fit = _fit_sphere_center_cam(pts_cam, uc, vc, r_px, intr, cfg)
        if fit is None:
            continue
        center_cam, radius_m, fit_rms_mm, inlier_count = fit
        center_base = (R_bc @ center_cam) + t_bc
        if not _in_workspace_roi(center_base, cfg):
            continue

        score = circularity * float(np.sqrt(inlier_count)) / (1.0 + 0.1 * fit_rms_mm)
        if score > best_score:
            best_score = score
            best_det = BallDetection(
                center_cam=center_cam,
                center_base=center_base,
                pose_base=build_ball_pose_se3(center_base, cfg.orientation_mode),
                radius_m=radius_m,
                fit_rms_mm=fit_rms_mm,
                inlier_count=inlier_count,
                circularity=circularity,
                center_px=(uc, vc),
                radius_px=r_px,
                contour=cnt,
                timestamp=frame.timestamp,
            )

    return best_det


class BallPoseFilter:
    """Rolling spatial median filter with automatic jump and timeout reset."""

    def __init__(self, window: int = 5, jump_reset_m: float = 0.04, timeout_s: float = 0.5):
        self._window = max(1, int(window))
        self._jump_reset_m = float(jump_reset_m)
        self._timeout_s = float(timeout_s)
        self._centers: deque[np.ndarray] = deque(maxlen=self._window)
        self._radii: deque[float] = deque(maxlen=self._window)
        self._last_ts: float | None = None

    def reset(self) -> None:
        self._centers.clear()
        self._radii.clear()
        self._last_ts = None

    def update(self, det: BallDetection, orientation_mode: str = "top_down") -> BallDetection:
        if self._last_ts is not None and (det.timestamp - self._last_ts) > self._timeout_s:
            self.reset()
        if self._centers:
            cur_med = np.median(np.stack(self._centers, axis=0), axis=0)
            if float(np.linalg.norm(det.center_base - cur_med)) > self._jump_reset_m:
                self.reset()

        self._centers.append(det.center_base.copy())
        self._radii.append(float(det.radius_m))
        self._last_ts = float(det.timestamp)

        med_center = np.median(np.stack(self._centers, axis=0), axis=0)
        med_radius = float(np.median(self._radii))
        return BallDetection(
            center_cam=det.center_cam,
            center_base=med_center,
            pose_base=build_ball_pose_se3(med_center, orientation_mode),
            radius_m=med_radius,
            fit_rms_mm=det.fit_rms_mm,
            inlier_count=det.inlier_count,
            circularity=det.circularity,
            center_px=det.center_px,
            radius_px=det.radius_px,
            contour=det.contour,
            timestamp=det.timestamp,
        )


def decode_depth_image(data: bytes | bytearray | memoryview, height: int, width: int, encoding: str) -> np.ndarray:
    """Decode ROS 2 sensor_msgs/Image depth buffer (16UC1 mm or 32FC1 m) to float32 meters."""
    enc = encoding.strip().lower()
    if enc in ("16uc1", "mono16"):
        raw = np.frombuffer(data, dtype=np.uint16).reshape((height, width))
        return raw.astype(np.float32) * 1e-3
    if enc == "32fc1":
        return np.frombuffer(data, dtype=np.float32).reshape((height, width)).copy()
    raise ValueError(f"Unsupported depth image encoding: {encoding!r} (expected 16UC1 or 32FC1)")


def render_detection_overlay(
    rgb: np.ndarray,
    det: BallDetection | None,
    T_base_cam: np.ndarray,
    intrinsics: CameraIntrinsics,
) -> np.ndarray:
    """Draw 2D contour, 2D centroid, projected 3D center, and base_link XYZ readout onto RGB."""
    out = rgb.copy()
    if det is None:
        cv2.putText(out, "Blue ball: not detected", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 190, 60), 2)
        return out

    cv2.drawContours(out, [det.contour], -1, (0, 255, 128), 2)
    u2, v2 = int(round(det.center_px[0])), int(round(det.center_px[1]))
    cv2.drawMarker(out, (u2, v2), (255, 255, 0), markerType=cv2.MARKER_CROSS, markerSize=14, thickness=2)

    # Project the 3D base_link center back into the image for visual alignment verification.
    T_cam_base = np.linalg.inv(T_base_cam)
    p_cam = (T_cam_base[:3, :3] @ det.center_base) + T_cam_base[:3, 3]
    if p_cam[2] > 0.05:
        u3 = int(round(intrinsics.fx * (p_cam[0] / p_cam[2]) + intrinsics.cx))
        v3 = int(round(intrinsics.fy * (p_cam[1] / p_cam[2]) + intrinsics.cy))
        cv2.circle(out, (u3, v3), 5, (255, 60, 220), -1)

    p = det.center_base
    line1 = f"Ball base: ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m"
    line2 = f"D={2000.0 * det.radius_m:.1f} mm  RMS={det.fit_rms_mm:.1f} mm  pts={det.inlier_count}"
    cv2.rectangle(out, (6, 6), (420, 58), (15, 18, 26), -1)
    cv2.putText(out, line1, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (80, 255, 160), 2)
    cv2.putText(out, line2, (12, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (220, 230, 245), 1)
    return out
