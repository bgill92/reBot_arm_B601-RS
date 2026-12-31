"""Offline synthetic depth-camera tests for single-pose warm-start + ICP extrinsics calibration."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation

PKG_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PKG_ROOT / "rebot_arm_rs_roboplan"))

from extrinsics_calibration import (  # noqa: E402
    DEFAULT_EXTRINSICS_PATH,
    UrdfSurfaceModel,
    load_extrinsics_yaml,
    look_at_camera_se3,
    refine_single_pose_icp,
    remove_table_plane,
    render_rgb_urdf_overlay,
    save_extrinsics_yaml,
)
from orbbec_rgbd import CameraIntrinsics, backproject_rgbd  # noqa: E402


def _build_urdf_surface() -> UrdfSurfaceModel:
    from ament_index_python.packages import get_package_share_directory

    share_dir = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
    urdf_xml = subprocess.check_output(
        ["xacro", str(share_dir / "urdf" / "rebot_arm_rs.urdf.xacro"), "hardware_interface:=mock"],
        text=True,
    )
    return UrdfSurfaceModel(urdf_xml, package_dirs=[str(share_dir.parent)], total_samples=7000)


@pytest.fixture(scope="module")
def urdf_surface() -> UrdfSurfaceModel:
    return _build_urdf_surface()


def _synthetic_intrinsics() -> CameraIntrinsics:
    # Matches actual Orbbec Gemini 335 640x480 intrinsics at stride=2 (320x240, same as ICP input).
    return CameraIntrinsics(width=320, height=240, fx=230.5, fy=230.5, cx=160.0, cy=120.0)


def _render_zbuffer_depth(
    scene_mesh: trimesh.Trimesh,
    T_base_cam: np.ndarray,
    intrinsics: CameraIntrinsics,
    n_samples: int = 240000,
    noise_sigma_m: float = 0.003,
    outlier_frac: float = 0.02,
    seed: int = 42,
) -> np.ndarray:
    """Render a pinhole Z-buffer depth image (meters) via dense surface sampling (zero extra deps)."""
    pts, face_idx = trimesh.sample.sample_surface(scene_mesh, n_samples, seed=seed)
    normals = np.asarray(scene_mesh.face_normals[face_idx], dtype=np.float64)

    # Front-face cull from camera optical center so inner/back walls do not leak through.
    cam_origin = T_base_cam[:3, 3]
    front = np.sum(normals * (cam_origin[None, :] - pts), axis=1) > 0.0
    pts = pts[front]

    T_cam_base = np.linalg.inv(T_base_cam)
    pts_cam = (pts @ T_cam_base[:3, :3].T) + T_cam_base[:3, 3]
    in_front = (pts_cam[:, 2] > 0.25) & (pts_cam[:, 2] < 2.5)
    pts_cam = pts_cam[in_front]

    h, w = intrinsics.height, intrinsics.width
    u = np.round(intrinsics.fx * (pts_cam[:, 0] / pts_cam[:, 2]) + intrinsics.cx).astype(np.int32)
    v = np.round(intrinsics.fy * (pts_cam[:, 1] / pts_cam[:, 2]) + intrinsics.cy).astype(np.int32)
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    u, v, z = u[inside], v[inside], pts_cam[inside, 2].astype(np.float32)

    zbuf = np.full((h, w), np.inf, dtype=np.float32)
    np.minimum.at(zbuf, (v, u), z)
    depth = np.where(np.isfinite(zbuf), zbuf, 0.0).astype(np.float32)

    rng = np.random.default_rng(seed + 1)
    valid_mask = depth > 0.0
    if noise_sigma_m > 0.0 and np.any(valid_mask):
        depth[valid_mask] += rng.normal(0.0, noise_sigma_m, size=int(np.sum(valid_mask))).astype(np.float32)
    if outlier_frac > 0.0 and np.any(valid_mask):
        valid_idx = np.flatnonzero(valid_mask.ravel())
        n_out = max(1, int(len(valid_idx) * outlier_frac))
        out_idx = rng.choice(valid_idx, size=n_out, replace=False)
        depth.ravel()[out_idx] += rng.uniform(-0.08, 0.08, size=n_out).astype(np.float32)

    return np.clip(depth, 0.0, 3.0)


def _scene_with_table_and_wall(robot_mesh: trimesh.Trimesh, include_clutter: bool = False) -> trimesh.Trimesh:
    table = trimesh.creation.box(extents=(1.8, 1.8, 0.02))
    table.apply_translation([0.0, 0.0, -0.01])
    back_wall = trimesh.creation.box(extents=(0.04, 1.8, 1.2))
    back_wall.apply_translation([-0.65, 0.0, 0.60])
    parts = [robot_mesh, table, back_wall]
    if include_clutter:
        # Synthetic mug/box sitting 6 cm from the gripper tip.
        mug = trimesh.creation.cylinder(radius=0.04, height=0.11, sections=20)
        mug.apply_translation([0.40, 0.08, 0.055])
        parts.append(mug)
    return trimesh.util.concatenate(parts)


def _pose_errors(T_est: np.ndarray, T_gt: np.ndarray) -> tuple[float, float]:
    trans_mm = float(np.linalg.norm(T_est[:3, 3] - T_gt[:3, 3]) * 1000.0)
    R_err = T_est[:3, :3].T @ T_gt[:3, :3]
    rot_deg = float(np.degrees(Rotation.from_matrix(R_err).magnitude()))
    return trans_mm, rot_deg


def _perturb_pose(T_gt: np.ndarray, trans_m: list[float], rot_deg: list[float]) -> np.ndarray:
    T_p = T_gt.copy()
    T_p[:3, :3] = Rotation.from_euler("xyz", rot_deg, degrees=True).as_matrix() @ T_gt[:3, :3]
    T_p[:3, 3] = T_gt[:3, 3] + np.asarray(trans_m, dtype=np.float64)
    return T_p


def test_table_plane_removal_preserves_arm(urdf_surface: UrdfSurfaceModel):
    assert len(urdf_surface.joint_names) == urdf_surface.model.nq == 7
    q_home = np.zeros(urdf_surface.model.nq)
    robot_mesh = urdf_surface.combined_world_mesh(q_home)
    scene_mesh = _scene_with_table_and_wall(robot_mesh)

    T_gt = look_at_camera_se3([0.65, -0.55, 0.45], [0.05, 0.0, 0.16])
    intr = _synthetic_intrinsics()
    depth = _render_zbuffer_depth(scene_mesh, T_gt, intr, noise_sigma_m=0.002, outlier_frac=0.0, seed=1)
    pts_cam, _ = backproject_rgbd(depth, intr, min_depth=0.25, max_depth=2.0)
    pts_base = (pts_cam.astype(np.float64) @ T_gt[:3, :3].T) + T_gt[:3, 3]

    keep, info = remove_table_plane(pts_base, min_z=0.015)
    assert info["table_detected"] is True
    assert abs(info["table_z"]) < 0.012
    assert info["table_tilt_deg"] < 3.0
    kept_pts = pts_base[keep]
    # Table points near z=0 are removed while elevated arm links remain intact.
    assert np.all(kept_pts[:, 2] >= 0.015)
    assert int(np.sum(kept_pts[:, 2] > 0.10)) > 200


@pytest.mark.parametrize(
    "name,cam_pos,perturb_t,perturb_r",
    [
        ("front_right", [0.65, -0.55, 0.45], [0.05, -0.04, 0.04], [6.0, -5.0, 8.0]),
        ("front_left", [0.62, 0.52, 0.42], [-0.05, 0.04, -0.03], [-5.0, 6.0, -7.0]),
        ("side_right", [0.05, -0.78, 0.38], [0.06, 0.04, -0.03], [7.0, 4.0, -8.0]),
        ("side_left", [0.08, 0.75, 0.40], [-0.04, -0.05, 0.04], [-6.0, -5.0, 9.0]),
        ("elevated_front", [0.55, -0.35, 0.70], [0.04, 0.05, -0.04], [5.0, -7.0, 6.0]),
    ],
)
def test_single_pose_home_icp_viewpoints(
    urdf_surface: UrdfSurfaceModel,
    name: str,
    cam_pos: list[float],
    perturb_t: list[float],
    perturb_r: list[float],
):
    q_home = np.zeros(urdf_surface.model.nq)
    model_pts, model_normals = urdf_surface.sample_world(q_home)
    scene_mesh = _scene_with_table_and_wall(urdf_surface.combined_world_mesh(q_home))

    T_gt = look_at_camera_se3(cam_pos, [0.05, 0.0, 0.16])
    intr = _synthetic_intrinsics()
    # Temporal averaging over 15 frames reduces single-frame 3 mm noise to ~1 mm.
    depth = _render_zbuffer_depth(scene_mesh, T_gt, intr, noise_sigma_m=0.0012, outlier_frac=0.02, seed=10)
    pts_cam, _ = backproject_rgbd(depth, intr, min_depth=0.25, max_depth=1.8)

    T_init = _perturb_pose(T_gt, perturb_t, perturb_r)
    res = refine_single_pose_icp(
        pts_cam=pts_cam,
        model_pts_base=model_pts,
        model_normals_base=model_normals,
        init_T_base_cam=T_init,
        strip_table=True,
        min_z=0.015,
    )
    trans_mm, rot_deg = _pose_errors(res.T_base_cam, T_gt)
    assert trans_mm < 5.0, f"{name}: translation error {trans_mm:.2f} mm"
    assert rot_deg < 1.0, f"{name}: rotation error {rot_deg:.2f} deg"
    assert res.median_err_mm < 4.0


def test_clutter_near_gripper_robustness(urdf_surface: UrdfSurfaceModel):
    q_home = np.zeros(urdf_surface.model.nq)
    model_pts, model_normals = urdf_surface.sample_world(q_home)
    scene_mesh = _scene_with_table_and_wall(urdf_surface.combined_world_mesh(q_home), include_clutter=True)

    T_gt = look_at_camera_se3([0.60, -0.55, 0.44], [0.05, 0.0, 0.16])
    intr = _synthetic_intrinsics()
    depth = _render_zbuffer_depth(scene_mesh, T_gt, intr, noise_sigma_m=0.0015, outlier_frac=0.02, seed=99)
    pts_cam, _ = backproject_rgbd(depth, intr, min_depth=0.25, max_depth=1.8)

    T_init = _perturb_pose(T_gt, [0.04, -0.04, 0.03], [5.0, -4.0, 6.0])
    res = refine_single_pose_icp(pts_cam, model_pts, model_normals, T_init, strip_table=True, min_z=0.015)
    trans_mm, rot_deg = _pose_errors(res.T_base_cam, T_gt)
    assert trans_mm < 6.0
    assert rot_deg < 1.2


def test_yaml_roundtrip_and_rgb_overlay(urdf_surface: UrdfSurfaceModel, tmp_path: Path):
    assert DEFAULT_EXTRINSICS_PATH == PKG_ROOT / "config" / "camera_extrinsics.yaml"
    q_home = np.zeros(urdf_surface.model.nq)
    model_pts, model_normals = urdf_surface.sample_world(q_home)
    T_gt = look_at_camera_se3([0.65, -0.55, 0.45], [0.05, 0.0, 0.16])
    intr = _synthetic_intrinsics()

    yaml_file = tmp_path / "camera_extrinsics.yaml"
    save_extrinsics_yaml(yaml_file, T_gt, intrinsics=intr)
    loaded = load_extrinsics_yaml(yaml_file)
    trans_mm, rot_deg = _pose_errors(loaded["T_base_cam"], T_gt)
    assert trans_mm < 1e-6
    assert rot_deg < 1e-6
    assert loaded["parent_frame"] == "base_link"
    assert loaded["child_frame"] == "gemini_color_optical_frame"
    assert loaded["intrinsics"]["width"] == intr.width

    blank_rgb = np.zeros((intr.height, intr.width, 3), dtype=np.uint8)
    overlay = render_rgb_urdf_overlay(blank_rgb, intr, T_gt, model_pts, model_normals)
    assert overlay.shape == blank_rgb.shape
    # Projected URDF outline draws bright green pixels onto the image.
    assert int(np.sum(overlay[:, :, 1] > 150)) > 150


def test_degenerate_planar_patch_triggers_conditioning_warning():
    # A tiny flat planar patch cannot constrain in-plane translation or normal rotation.
    xs, ys = np.meshgrid(np.linspace(-0.05, 0.05, 10), np.linspace(-0.05, 0.05, 10))
    pts = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 0.20)))
    normals = np.tile(np.array([[0.0, 0.0, 1.0]]), (len(pts), 1))
    T_gt = look_at_camera_se3([0.0, 0.0, 0.80], [0.0, 0.0, 0.20], world_up=[0.0, 1.0, 0.0])
    T_cam_base = np.linalg.inv(T_gt)
    pts_cam = (pts @ T_cam_base[:3, :3].T) + T_cam_base[:3, 3]

    res = refine_single_pose_icp(pts_cam, pts, normals, T_gt, strip_table=False)
    assert not np.isfinite(res.condition_number) or res.condition_number > 35.0
    assert any("conditioning" in w.lower() for w in res.warnings)
