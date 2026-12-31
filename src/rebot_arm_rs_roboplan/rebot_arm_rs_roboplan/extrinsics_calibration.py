"""Single-pose warm-start + robust point-to-plane ICP camera-to-robot calibration.

Solves T_base_cam in SE(3) mapping points from the aligned camera optical frame
(`gemini_color_optical_frame`, +X right, +Y down, +Z forward) into `base_link`.
Pure Python using packages already in pixi.toml: numpy, scipy, cv2, trimesh, pinocchio.
"""

from __future__ import annotations

import os
import tempfile
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import pinocchio as pin
import trimesh
import yaml
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from orbbec_rgbd import CameraIntrinsics

def _resolve_default_extrinsics_path() -> Path:
    src_cfg = Path(__file__).resolve().parent.parent / "config"
    if src_cfg.is_dir():
        return src_cfg / "camera_extrinsics.yaml"
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("rebot_arm_rs_roboplan")) / "config" / "camera_extrinsics.yaml"
    except Exception:
        return Path.home() / ".config" / "rebot_arm_rs" / "camera_extrinsics.yaml"


DEFAULT_EXTRINSICS_PATH = _resolve_default_extrinsics_path()
DEFAULT_PARENT_FRAME = "base_link"
DEFAULT_CHILD_FRAME = "gemini_color_optical_frame"


def se3_exp(xi: np.ndarray) -> np.ndarray:
    """Map twist xi = [wx, wy, wz, vx, vy, vz] to a 4x4 SE(3) matrix."""
    omega = np.asarray(xi[:3], dtype=np.float64)
    v = np.asarray(xi[3:6], dtype=np.float64)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_rotvec(omega).as_matrix()
    T[:3, 3] = v
    return T


def se3_to_xyz_rpy_deg(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return translation (m) and intrinsic XYZ Euler angles (deg) for UI sliders."""
    xyz = np.asarray(T[:3, 3], dtype=np.float64).copy()
    rpy_deg = Rotation.from_matrix(T[:3, :3]).as_euler("xyz", degrees=True)
    return xyz, rpy_deg


def xyz_rpy_deg_to_se3(xyz: np.ndarray, rpy_deg: np.ndarray) -> np.ndarray:
    """Build 4x4 SE(3) from translation (m) and extrinsic/intrinsic XYZ Euler angles (deg)."""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
    T[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return T


def look_at_camera_se3(
    cam_pos_base: np.ndarray | list[float],
    target_base: np.ndarray | list[float] = (0.05, 0.0, 0.16),
    world_up: np.ndarray | list[float] = (0.0, 0.0, 1.0),
) -> np.ndarray:
    """Build T_base_cam in OpenCV optical convention (+Z forward, +X right, +Y down)."""
    pos = np.asarray(cam_pos_base, dtype=np.float64)
    target = np.asarray(target_base, dtype=np.float64)
    up = np.asarray(world_up, dtype=np.float64)

    z_axis = target - pos
    z_norm = float(np.linalg.norm(z_axis))
    if z_norm < 1e-6:
        raise ValueError("cam_pos_base and target_base must not coincide")
    z_axis /= z_norm

    x_axis = np.cross(z_axis, up)
    x_norm = float(np.linalg.norm(x_axis))
    if x_norm < 1e-6:
        x_axis = np.cross(z_axis, np.array([1.0, 0.0, 0.0]))
        x_axis /= float(np.linalg.norm(x_axis))
    else:
        x_axis /= x_norm
    y_axis = np.cross(z_axis, x_axis)

    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = x_axis
    T[:3, 1] = y_axis
    T[:3, 2] = z_axis
    T[:3, 3] = pos
    return T


CAMERA_PRESETS: dict[str, tuple[list[float], list[float]]] = {
    "Front-Right": ([0.65, -0.55, 0.45], [0.05, 0.0, 0.16]),
    "Front-Left": ([0.65, 0.55, 0.45], [0.05, 0.0, 0.16]),
    "Side-Right": ([0.05, -0.80, 0.40], [0.05, 0.0, 0.16]),
    "Side-Left": ([0.05, 0.80, 0.40], [0.05, 0.0, 0.16]),
    "Elevated Front": ([0.55, -0.35, 0.72], [0.05, 0.0, 0.14]),
}


def preset_camera_pose(name: str) -> np.ndarray:
    """Return a warm-start T_base_cam for a named tripod preset."""
    if name not in CAMERA_PRESETS:
        raise KeyError(f"Unknown preset '{name}'; valid: {list(CAMERA_PRESETS)}")
    pos, target = CAMERA_PRESETS[name]
    return look_at_camera_se3(pos, target)


def _parse_origin(elem: ET.Element | None) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    if elem is None:
        return T
    xyz_str = elem.attrib.get("xyz", "0 0 0")
    rpy_str = elem.attrib.get("rpy", "0 0 0")
    xyz = [float(v) for v in xyz_str.split()]
    rpy = [float(v) for v in rpy_str.split()]
    T[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = xyz
    return T


def _resolve_package_uri(uri: str, package_dirs: list[str]) -> Path:
    if uri.startswith("package://"):
        rel = uri[len("package://") :]
        for base in package_dirs:
            candidate = Path(base) / rel
            if candidate.exists():
                return candidate
        raise FileNotFoundError(f"Could not resolve '{uri}' in {package_dirs}")
    path = Path(uri.removeprefix("file://"))
    if not path.exists():
        raise FileNotFoundError(f"Mesh file not found: {path}")
    return path


class UrdfSurfaceModel:
    """Pre-sampled URDF visual mesh surface points and outward unit normals driven by Pinocchio FK."""

    def __init__(
        self,
        urdf_xml: str,
        package_dirs: list[str],
        total_samples: int = 3500,
        exclude_links: set[str] | None = None,
        seed: int = 0,
    ):
        self._package_dirs = [str(p) for p in package_dirs]
        exclude = exclude_links or set()

        tmp_path = None
        try:
            with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as handle:
                handle.write(urdf_xml)
                tmp_path = handle.name
            self.model, self.cmodel, self.vmodel = pin.buildModelsFromUrdf(
                tmp_path, package_dirs=self._package_dirs, mimic=True
            )
        finally:
            if tmp_path and os.path.exists(tmp_path):
                os.unlink(tmp_path)

        self.data = self.model.createData()
        # With mimic=True, mimic joints appear in model.names but have nq == 0.
        self.joint_names = [
            self.model.names[i]
            for i in range(1, self.model.njoints)
            if self.model.joints[i].nq > 0
        ]

        # Load visual meshes per link from the URDF XML.
        root = ET.fromstring(urdf_xml)
        raw_link_meshes: list[tuple[str, int, trimesh.Trimesh]] = []
        for link_el in root.findall("link"):
            link_name = link_el.attrib.get("name", "")
            if not link_name or link_name in exclude:
                continue
            if not self.model.existFrame(link_name):
                continue
            fid = int(self.model.getFrameId(link_name))
            link_parts: list[trimesh.Trimesh] = []
            for vis_el in link_el.findall("visual"):
                mesh_el = vis_el.find("./geometry/mesh")
                if mesh_el is None:
                    continue
                filename = mesh_el.attrib.get("filename", "")
                if not filename:
                    continue
                mesh_path = _resolve_package_uri(filename, self._package_dirs)
                loaded = trimesh.load(mesh_path, force="mesh")
                if not isinstance(loaded, trimesh.Trimesh) or len(loaded.faces) == 0:
                    continue
                scale_str = mesh_el.attrib.get("scale")
                if scale_str:
                    scale = np.array([float(v) for v in scale_str.split()], dtype=np.float64)
                    loaded = loaded.copy()
                    loaded.apply_scale(scale)
                origin_T = _parse_origin(vis_el.find("origin"))
                if not np.allclose(origin_T, np.eye(4)):
                    loaded = loaded.copy()
                    loaded.apply_transform(origin_T)
                link_parts.append(loaded)
            if link_parts:
                combined = link_parts[0] if len(link_parts) == 1 else trimesh.util.concatenate(link_parts)
                raw_link_meshes.append((link_name, fid, combined))

        if not raw_link_meshes:
            raise RuntimeError("No visual meshes loaded from URDF")

        areas = np.array([max(1e-6, float(m.area)) for _, _, m in raw_link_meshes], dtype=np.float64)
        counts = np.maximum(25, np.round(total_samples * areas / np.sum(areas)).astype(int))

        self._link_samples: list[tuple[str, int, np.ndarray, np.ndarray]] = []
        self._link_meshes: list[tuple[str, int, trimesh.Trimesh]] = raw_link_meshes
        for idx, ((link_name, fid, mesh), n_pts) in enumerate(zip(raw_link_meshes, counts)):
            pts, face_idx = trimesh.sample.sample_surface(mesh, int(n_pts), seed=seed + idx)
            normals = np.asarray(mesh.face_normals[face_idx], dtype=np.float64)
            norms = np.linalg.norm(normals, axis=1, keepdims=True)
            valid = (norms[:, 0] > 1e-8) & np.all(np.isfinite(pts), axis=1)
            pts = np.asarray(pts[valid], dtype=np.float64)
            normals = normals[valid] / norms[valid]
            self._link_samples.append((link_name, fid, pts, normals))

    def sample_world(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return posed surface points and outward unit normals in `base_link`."""
        q_vec = np.asarray(q, dtype=np.float64).reshape(-1)
        if q_vec.size != self.model.nq:
            raise ValueError(f"Expected q of length {self.model.nq}, got {q_vec.size}")
        pin.framesForwardKinematics(self.model, self.data, q_vec)

        all_pts: list[np.ndarray] = []
        all_normals: list[np.ndarray] = []
        for _, fid, pts, normals in self._link_samples:
            oMf = self.data.oMf[fid]
            R = oMf.rotation
            t = oMf.translation
            all_pts.append((pts @ R.T) + t)
            all_normals.append(normals @ R.T)
        return np.vstack(all_pts), np.vstack(all_normals)

    def combined_world_mesh(self, q: np.ndarray) -> trimesh.Trimesh:
        """Return a single posed Trimesh in `base_link` (used by tests and silhouette helpers)."""
        q_vec = np.asarray(q, dtype=np.float64).reshape(-1)
        pin.framesForwardKinematics(self.model, self.data, q_vec)
        parts: list[trimesh.Trimesh] = []
        for _, fid, mesh in self._link_meshes:
            oMf = self.data.oMf[fid]
            T = np.eye(4, dtype=np.float64)
            T[:3, :3] = oMf.rotation
            T[:3, 3] = oMf.translation
            m = mesh.copy()
            m.apply_transform(T)
            parts.append(m)
        return trimesh.util.concatenate(parts)


def voxel_downsample(pts: np.ndarray, voxel_size: float) -> np.ndarray:
    """Fast pure-NumPy 3D voxel centroid downsampling."""
    if voxel_size <= 0.0 or len(pts) == 0:
        return np.asarray(pts, dtype=np.float64)
    pts64 = np.asarray(pts, dtype=np.float64)
    coords = np.floor(pts64 / voxel_size).astype(np.int64)
    _, inv, counts = np.unique(coords, axis=0, return_inverse=True, return_counts=True)
    out = np.zeros((len(counts), 3), dtype=np.float64)
    np.add.at(out, inv, pts64)
    out /= counts[:, None]
    return out


def remove_table_plane(
    pts_base: np.ndarray,
    z_band: float = 0.18,
    plane_tol: float = 0.012,
    min_z: float = 0.015,
    normal_cos_min: float = 0.85,
    n_iters: int = 120,
    seed: int = 0,
) -> tuple[np.ndarray, dict]:
    """Strip the horizontal tabletop plane near z ~= 0 via RANSAC plus an optional z floor cut.

    When a tabletop plane is found, points at or below `max(plane_tol, min_z)` above that
    physical plane are removed so warm-start Z offsets never accidentally clip the robot arm.
    """
    pts = np.asarray(pts_base, dtype=np.float64)
    if len(pts) == 0:
        return np.zeros(0, dtype=bool), {"table_detected": False, "removed_count": 0}

    band_idx = np.flatnonzero(np.abs(pts[:, 2]) <= z_band)
    keep = np.ones(len(pts), dtype=bool)
    info: dict[str, object] = {
        "table_detected": False,
        "table_z": None,
        "table_tilt_deg": None,
        "removed_count": 0,
    }

    if len(band_idx) >= 50:
        band_pts = pts[band_idx]
        # Subsample band for fast RANSAC scoring when the full scene cloud is large.
        rng = np.random.default_rng(seed)
        score_pts = band_pts if len(band_pts) <= 4000 else band_pts[rng.choice(len(band_pts), 4000, replace=False)]
        best_inliers = 0
        best_plane: tuple[np.ndarray, float] | None = None

        for _ in range(n_iters):
            sample = score_pts[rng.choice(len(score_pts), size=3, replace=False)]
            n = np.cross(sample[1] - sample[0], sample[2] - sample[0])
            norm = float(np.linalg.norm(n))
            if norm < 1e-7:
                continue
            n /= norm
            if n[2] < 0.0:
                n = -n
            if n[2] < normal_cos_min:
                continue
            d = -float(np.dot(n, sample[0]))
            inliers = int(np.sum(np.abs(score_pts @ n + d) <= plane_tol))
            if inliers > best_inliers:
                best_inliers = inliers
                best_plane = (n, d)

        if best_plane is not None and best_inliers >= max(50, int(0.20 * len(score_pts))):
            n, d = best_plane
            inlier_pts = band_pts[np.abs(band_pts @ n + d) <= plane_tol]
            centroid = np.mean(inlier_pts, axis=0)
            _, _, vh = np.linalg.svd(inlier_pts - centroid, full_matrices=False)
            n = vh[-1]
            if n[2] < 0.0:
                n = -n
            if n[2] >= normal_cos_min:
                signed_dist = (pts - centroid) @ n
                clearance = max(plane_tol, float(min_z) if min_z is not None else plane_tol)
                keep &= signed_dist > clearance
                info["table_detected"] = True
                info["table_z"] = float(centroid[2])
                info["table_tilt_deg"] = float(np.degrees(np.arccos(np.clip(n[2], -1.0, 1.0))))

    if not info["table_detected"] and min_z is not None:
        keep &= pts[:, 2] >= float(min_z)

    info["removed_count"] = int(np.sum(~keep))
    return keep, info


@dataclass
class CalibrationResult:
    """Output of single-pose point-to-plane ICP calibration."""

    T_base_cam: np.ndarray
    median_err_mm: float
    rms_err_mm: float
    inlier_ratio: float
    inlier_count: int
    condition_number: float
    table_info: dict = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)
    iterations: int = 0
    elapsed_s: float = 0.0


def _check_conditioning(
    pts_base: np.ndarray,
    normals_base: np.ndarray,
    residuals: np.ndarray,
    huber_scale: float,
    char_length: float = 0.25,
) -> float:
    """Compute scaled 6x6 point-to-plane Gauss-Newton Jacobian condition number."""
    if len(pts_base) < 12:
        return float("inf")
    abs_r = np.abs(residuals)
    weights = np.where(abs_r <= huber_scale, 1.0, huber_scale / np.maximum(abs_r, 1e-9))
    sqrt_w = np.sqrt(weights)[:, None]
    # Scale rotation columns by characteristic arm radius so rotation & translation have matched units.
    J_rot = np.cross(pts_base, normals_base) / char_length
    J_trans = normals_base
    J = np.hstack((J_rot, J_trans)) * sqrt_w
    s = np.linalg.svd(J, compute_uv=False)
    if s[-1] < 1e-9:
        return float("inf")
    return float(s[0] / s[-1])


def refine_single_pose_icp(
    pts_cam: np.ndarray,
    model_pts_base: np.ndarray,
    model_normals_base: np.ndarray,
    init_T_base_cam: np.ndarray,
    strip_table: bool = True,
    min_z: float = 0.015,
    voxel_size: float = 0.005,
    stages: tuple[tuple[float, int, str, float], ...] = (
        (0.24, 20, "p2p", 0.045),
        (0.07, 18, "hybrid", 0.010),
        (0.025, 20, "p2l", 0.005),
    ),
) -> CalibrationResult:
    """Refine a human warm-start T_base_cam via coarse-to-fine front-face Cauchy ICP.

    Stage 1 (p2p) pulls across ~15 cm / ~15 deg warm-start errors without tangential
    sliding; Stage 2 (hybrid p2l + 0.15*p2p) locks axial and normal constraints; Stage 3
    (pure p2l, Cauchy loss) converges tightly while ignoring nearby clutter and outliers.
    """
    t0 = time.monotonic()
    pts_cam_ds = voxel_downsample(pts_cam, voxel_size)
    if len(pts_cam_ds) < 30:
        raise ValueError(f"Point cloud has too few valid points ({len(pts_cam_ds)})")

    model_pts = np.asarray(model_pts_base, dtype=np.float64)
    model_normals = np.asarray(model_normals_base, dtype=np.float64)
    T = np.asarray(init_T_base_cam, dtype=np.float64).copy()

    # Run table-plane RANSAC on the full scene cloud BEFORE cropping so the tabletop has full support.
    pts_cam_clean = pts_cam_ds
    table_info: dict = {"table_detected": False, "removed_count": 0}
    if strip_table:
        pts_base_all = (pts_cam_ds @ T[:3, :3].T) + T[:3, 3]
        keep_mask, table_info = remove_table_plane(pts_base_all, min_z=min_z)
        if int(np.sum(keep_mask)) >= 30:
            pts_cam_clean = pts_cam_ds[keep_mask]

    # Generous ROI pre-crop around the URDF so arm points stay in play even under ~15 cm warm-start error.
    max_stage_r = max(r for r, _, _, _ in stages)
    bbox_lo = model_pts.min(axis=0) - (max_stage_r + 0.12)
    bbox_hi = model_pts.max(axis=0) + (max_stage_r + 0.12)
    pts_base_init = (pts_cam_clean @ T[:3, :3].T) + T[:3, 3]
    in_roi = np.all((pts_base_init >= bbox_lo) & (pts_base_init <= bbox_hi), axis=1)
    pts_cam_work = pts_cam_clean[in_roi]
    if len(pts_cam_work) < 30:
        raise ValueError(
            "Too few camera points near the URDF after warm-start crop. "
            "Drag the point cloud closer to the robot mesh and try again."
        )

    total_iters = 0
    final_p = np.empty((0, 3), dtype=np.float64)
    final_m = np.empty((0, 3), dtype=np.float64)
    final_n = np.empty((0, 3), dtype=np.float64)
    final_res = np.empty(0, dtype=np.float64)
    last_scale = stages[-1][3]

    for max_dist, max_iters, mode, robust_scale in stages:
        last_scale = robust_scale
        for _ in range(max_iters):
            total_iters += 1
            cam_origin = T[:3, 3]
            view_dir = cam_origin[None, :] - model_pts
            view_norm = np.linalg.norm(view_dir, axis=1, keepdims=True)
            cos_view = np.sum(model_normals * (view_dir / np.maximum(view_norm, 1e-8)), axis=1)
            front_mask = cos_view > 0.05
            if int(np.sum(front_mask)) >= 100:
                vis_pts = model_pts[front_mask]
                vis_normals = model_normals[front_mask]
            else:
                vis_pts = model_pts
                vis_normals = model_normals

            tree = cKDTree(vis_pts)
            pts_base = (pts_cam_work @ T[:3, :3].T) + T[:3, 3]
            dists, nn_idx = tree.query(pts_base, distance_upper_bound=max_dist)
            valid = np.isfinite(dists) & (nn_idx < len(vis_pts))
            if int(np.sum(valid)) < 30:
                raise ValueError(
                    f"Only {int(np.sum(valid))} correspondences within {max_dist * 100:.1f} cm of URDF. "
                    "Line up the point cloud closer to the arm mesh and retry."
                )

            p_cur = pts_base[valid]
            m_cur = vis_pts[nn_idx[valid]]
            n_cur = vis_normals[nn_idx[valid]]

            if mode == "p2p":
                def _residuals(xi: np.ndarray) -> np.ndarray:
                    R_inc = Rotation.from_rotvec(xi[:3]).as_matrix()
                    p_upd = (p_cur @ R_inc.T) + xi[3:6]
                    return (p_upd - m_cur).ravel()
            elif mode == "hybrid":
                def _residuals(xi: np.ndarray) -> np.ndarray:
                    R_inc = Rotation.from_rotvec(xi[:3]).as_matrix()
                    p_upd = (p_cur @ R_inc.T) + xi[3:6]
                    diff = p_upd - m_cur
                    p2l = np.sum(diff * n_cur, axis=1)
                    return np.concatenate((p2l, (0.15 * diff).ravel()))
            else:
                def _residuals(xi: np.ndarray) -> np.ndarray:
                    R_inc = Rotation.from_rotvec(xi[:3]).as_matrix()
                    p_upd = (p_cur @ R_inc.T) + xi[3:6]
                    return np.sum((p_upd - m_cur) * n_cur, axis=1)

            sol = least_squares(
                _residuals,
                np.zeros(6, dtype=np.float64),
                method="trf",
                loss="cauchy",
                f_scale=robust_scale,
                max_nfev=15,
            )
            xi = sol.x
            T = se3_exp(xi) @ T

            final_p = (p_cur @ Rotation.from_rotvec(xi[:3]).as_matrix().T) + xi[3:6]
            final_m = m_cur
            final_n = n_cur
            final_res = np.sum((final_p - final_m) * final_n, axis=1)

            if float(np.linalg.norm(xi[3:6])) < 1e-4 and float(np.linalg.norm(xi[:3])) < 1e-4:
                break

    # Final metrics against matched front-facing correspondences.
    abs_res = np.abs(final_res)
    median_err_mm = float(np.median(abs_res) * 1000.0) if len(abs_res) else float("inf")
    rms_err_mm = float(np.sqrt(np.mean(final_res**2)) * 1000.0) if len(abs_res) else float("inf")
    inlier_count = int(np.sum(abs_res <= 0.010))
    inlier_ratio = float(inlier_count / max(1, len(final_res)))
    cond = _check_conditioning(final_p, final_n, final_res, huber_scale=last_scale)

    warnings: list[str] = []
    if cond > 35.0:
        warnings.append(
            f"Weak geometric conditioning (cond={cond:.1f}); camera angle may be too head-on along arm X-axis."
        )
    if median_err_mm > 8.0:
        warnings.append(
            f"High residual ({median_err_mm:.1f} mm median); check 3D overlap & 2D RGB outline or try Undo + nudge."
        )
    if inlier_count < 100:
        warnings.append(f"Low inlier count ({inlier_count} pts within 10 mm); verify arm visibility and table cut.")

    return CalibrationResult(
        T_base_cam=T,
        median_err_mm=median_err_mm,
        rms_err_mm=rms_err_mm,
        inlier_ratio=inlier_ratio,
        inlier_count=inlier_count,
        condition_number=cond,
        table_info=table_info,
        warnings=warnings,
        iterations=total_iters,
        elapsed_s=time.monotonic() - t0,
    )


def render_rgb_urdf_overlay(
    rgb: np.ndarray,
    intrinsics: CameraIntrinsics,
    T_base_cam: np.ndarray,
    model_pts_base: np.ndarray,
    model_normals_base: np.ndarray | None = None,
) -> np.ndarray:
    """Project the calibrated URDF surface silhouette onto an RGB frame for 2D verification."""
    out = rgb.copy()
    h, w = out.shape[:2]
    T_cam_base = np.linalg.inv(T_base_cam)

    pts = np.asarray(model_pts_base, dtype=np.float64)
    if model_normals_base is not None:
        cam_origin = T_base_cam[:3, 3]
        view_dir = cam_origin[None, :] - pts
        cos_v = np.sum(model_normals_base * view_dir, axis=1)
        front = cos_v > 0.0
        if np.any(front):
            pts = pts[front]

    pts_cam = (pts @ T_cam_base[:3, :3].T) + T_cam_base[:3, 3]
    in_front = pts_cam[:, 2] > 0.05
    if not np.any(in_front):
        return out
    pts_cam = pts_cam[in_front]

    u = np.round(intrinsics.fx * (pts_cam[:, 0] / pts_cam[:, 2]) + intrinsics.cx).astype(np.int32)
    v = np.round(intrinsics.fy * (pts_cam[:, 1] / pts_cam[:, 2]) + intrinsics.cy).astype(np.int32)
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    if not np.any(inside):
        return out

    mask = np.zeros((h, w), dtype=np.uint8)
    mask[v[inside], u[inside]] = 255
    # Close tiny gaps between sampled points to form a clean silhouette outline.
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    tint = out.copy()
    tint[closed > 0] = (40, 230, 140)
    cv2.addWeighted(tint, 0.22, out, 0.78, 0.0, dst=out)
    cv2.drawContours(out, contours, -1, (0, 255, 128), 2)
    return out


def save_extrinsics_yaml(
    path: Path | str,
    T_base_cam: np.ndarray,
    intrinsics: CameraIntrinsics | None = None,
    result: CalibrationResult | None = None,
    parent_frame: str = DEFAULT_PARENT_FRAME,
    child_frame: str = DEFAULT_CHILD_FRAME,
) -> Path:
    """Persist calibrated T_base_cam to YAML (re-orthogonalized onto SO(3))."""
    out_path = Path(path).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    # Re-project rotation onto SO(3) to guard against numerical drift.
    rot = Rotation.from_matrix(T_base_cam[:3, :3])
    R_clean = rot.as_matrix()
    quat_xyzw = rot.as_quat()
    t_xyz = np.asarray(T_base_cam[:3, 3], dtype=np.float64)
    T_clean = np.eye(4, dtype=np.float64)
    T_clean[:3, :3] = R_clean
    T_clean[:3, 3] = t_xyz

    payload: dict[str, object] = {
        "parent_frame": parent_frame,
        "child_frame": child_frame,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "translation_xyz": [float(v) for v in t_xyz],
        "quaternion_xyzw": [float(v) for v in quat_xyzw],
        "matrix_4x4": [[float(v) for v in row] for row in T_clean],
    }
    if intrinsics is not None:
        payload["intrinsics"] = intrinsics.to_dict()
    if result is not None:
        payload["metrics"] = {
            "median_err_mm": round(float(result.median_err_mm), 3),
            "rms_err_mm": round(float(result.rms_err_mm), 3),
            "inlier_ratio": round(float(result.inlier_ratio), 4),
            "inlier_count": int(result.inlier_count),
            "condition_number": round(float(result.condition_number), 2)
            if np.isfinite(result.condition_number)
            else None,
            "warnings": list(result.warnings),
        }

    out_path.write_text(yaml.safe_dump(payload, sort_keys=False))
    return out_path


def load_extrinsics_yaml(path: Path | str) -> dict:
    """Load saved extrinsics YAML and return dict with `T_base_cam` (4x4 float64) plus metadata."""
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

    data["T_base_cam"] = T
    return data
