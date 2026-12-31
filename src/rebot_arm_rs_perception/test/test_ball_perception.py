"""Offline synthetic RGB-D tests for classical blue-ball perception and Pinocchio IK reachability."""

from __future__ import annotations

import os
import subprocess
import tempfile
from pathlib import Path

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from rebot_arm_rs_perception.ball_perception import (
    BallPoseFilter,
    PerceptionConfig,
    build_ball_pose_se3,
    decode_depth_image,
    detect_blue_ball,
    load_extrinsics_transform,
    render_detection_overlay,
)
from rebot_arm_rs_perception.orbbec_rgbd import CameraIntrinsics, RgbdFrame

PKG_ROOT = Path(__file__).resolve().parent.parent
REPO_ROOT = PKG_ROOT.parent.parent
DEFAULT_EXTRINSICS = REPO_ROOT / "src" / "rebot_arm_rs_roboplan" / "config" / "camera_extrinsics.yaml"
DEFAULT_PERCEPTION_CFG = PKG_ROOT / "config" / "perception.yaml"


def _camera_intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics(width=640, height=480, fx=461.0, fy=461.0, cx=320.0, cy=240.0)


def _camera_pose_base() -> np.ndarray:
    if DEFAULT_EXTRINSICS.exists():
        T, _, _ = load_extrinsics_transform(DEFAULT_EXTRINSICS)
        return T
    # Fallback tripod side-right camera pose looking across tabletop.
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_quat([0.7715, 0.0849, -0.0705, -0.6266]).as_matrix()
    T[:3, 3] = [0.37, -0.80, 0.20]
    return T


def _render_synthetic_rgbd(
    T_base_cam: np.ndarray,
    intr: CameraIntrinsics,
    spheres: list[tuple[list[float], float, tuple[int, int, int]]],
    noise_sigma_m: float = 0.002,
    add_specular: bool = True,
    add_flying_edges: bool = True,
    add_blue_bar_distractor: bool = False,
    seed: int = 7,
) -> RgbdFrame:
    """Analytic pinhole ray-traced RGB-D frame (table plane z=0 + colored spheres)."""
    h, w = intr.height, intr.width
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    # Ray directions in camera frame (+Z forward)
    rx = (uu - intr.cx) / intr.fx
    ry = (vv - intr.cy) / intr.fy
    rz = np.ones_like(rx)
    dirs_cam = np.stack((rx, ry, rz), axis=-1)
    norms = np.linalg.norm(dirs_cam, axis=-1, keepdims=True)
    dirs_cam_unit = dirs_cam / norms

    # Transform rays into base_link
    R_bc = T_base_cam[:3, :3]
    o_base = T_base_cam[:3, 3]
    dirs_base = np.einsum("ij,hwj->hwi", R_bc, dirs_cam_unit)

    rgb = np.full((h, w, 3), (185, 180, 172), dtype=np.uint8)
    depth_z = np.zeros((h, w), dtype=np.float32)

    # Intersect tabletop plane z = 0
    denom = dirs_base[:, :, 2]
    hit_table = denom < -1e-5
    t_table = np.full((h, w), np.inf, dtype=np.float64)
    t_table[hit_table] = -o_base[2] / denom[hit_table]
    valid_table = hit_table & (t_table > 0.25) & (t_table < 2.2)
    z_table = t_table * dirs_cam_unit[:, :, 2]
    depth_z[valid_table] = z_table[valid_table].astype(np.float32)
    rgb[valid_table] = (165, 155, 140)

    best_t = np.where(valid_table, t_table, np.inf)
    sphere_mask = np.zeros((h, w), dtype=np.uint8)

    # Intersect each sphere in base_link
    light_dir = np.array([0.3, -0.4, 0.86], dtype=np.float64)
    light_dir /= np.linalg.norm(light_dir)

    for center, radius, base_color in spheres:
        c = np.asarray(center, dtype=np.float64)
        oc = o_base - c
        b = np.einsum("hwi,i->hw", dirs_base, oc)
        c_term = float(np.dot(oc, oc) - radius * radius)
        disc = b * b - c_term
        hit = disc >= 0.0
        if not np.any(hit):
            continue
        t_hit = np.full((h, w), np.inf, dtype=np.float64)
        t_hit[hit] = -b[hit] - np.sqrt(disc[hit])
        front = hit & (t_hit > 0.20) & (t_hit < best_t)
        if not np.any(front):
            continue
        best_t[front] = t_hit[front]
        z_hit = t_hit[front] * dirs_cam_unit[front, 2]
        depth_z[front] = z_hit.astype(np.float32)
        sphere_mask[front] = 255

        # Simple Lambertian + optional bright white specular highlight
        p_hit = o_base[None, :] + t_hit[front, None] * dirs_base[front]
        n_hit = (p_hit - c[None, :]) / radius
        shade = np.clip(0.45 + 0.55 * (n_hit @ light_dir), 0.35, 1.0)
        shaded = np.clip(np.asarray(base_color, dtype=np.float64)[None, :] * shade[:, None], 0, 255)
        if add_specular:
            spec = np.clip(n_hit @ light_dir, 0.0, 1.0) ** 32
            shaded = np.clip(shaded + 220.0 * spec[:, None], 0, 255)
        rgb[front] = shaded.astype(np.uint8)

    if add_blue_bar_distractor:
        # Thin non-circular bright blue strip on the table (must fail circularity/fill gate).
        rgb[320:334, 80:220] = (20, 90, 240)

    rng = np.random.default_rng(seed)
    valid_d = depth_z > 0.0
    if noise_sigma_m > 0.0 and np.any(valid_d):
        depth_z[valid_d] += rng.normal(0.0, noise_sigma_m, size=int(np.sum(valid_d))).astype(np.float32)

    if add_flying_edges and np.any(sphere_mask > 0):
        # Corrupt 1-pixel rim of sphere with background table depth (classic stereo edge artifact).
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        rim = cv2.subtract(sphere_mask, cv2.erode(sphere_mask, k)) > 0
        depth_z[rim] += 0.12

    return RgbdFrame(rgb=rgb, depth_m=np.clip(depth_z, 0.0, 3.0), intrinsics=intr, timestamp=1.0)


@pytest.mark.parametrize(
    "ball_center",
    [
        [0.24, -0.12, 0.030],
        [0.30, 0.00, 0.030],
        [0.36, 0.12, 0.030],
        [0.42, -0.05, 0.030],
        [0.28, 0.16, 0.030],
    ],
)
def test_3d_center_accuracy_and_hemisphere_bias(ball_center: list[float]):
    T_base_cam = _camera_pose_base()
    intr = _camera_intrinsics()
    cfg = PerceptionConfig.from_yaml(DEFAULT_PERCEPTION_CFG)
    frame = _render_synthetic_rgbd(
        T_base_cam,
        intr,
        spheres=[(ball_center, 0.030, (25, 110, 235))],
        noise_sigma_m=0.002,
        add_specular=True,
        add_flying_edges=True,
        seed=11,
    )

    det = detect_blue_ball(frame, T_base_cam, cfg)
    assert det is not None, f"Failed to detect ball at {ball_center}"
    gt = np.asarray(ball_center, dtype=np.float64)
    err_mm = float(np.linalg.norm(det.center_base - gt) * 1000.0)
    assert err_mm < 5.0, f"3D center error {err_mm:.2f} mm >= 5.0 mm (est={det.center_base}, gt={gt})"
    assert abs(2.0 * det.radius_m - 0.060) < 0.005

    # Verify naive front-surface centroid would have suffered >15 mm hemisphere bias.
    mask = np.zeros(frame.depth_m.shape, dtype=np.uint8)
    cv2.drawContours(mask, [det.contour], -1, 255, thickness=-1)
    vv, uu = np.nonzero((mask > 0) & (frame.depth_m > 0.25))
    z = frame.depth_m[vv, uu].astype(np.float64)
    pts_cam = np.column_stack(((uu - intr.cx) * z / intr.fx, (vv - intr.cy) * z / intr.fy, z))
    naive_base = (T_base_cam[:3, :3] @ np.median(pts_cam, axis=0)) + T_base_cam[:3, 3]
    naive_err_mm = float(np.linalg.norm(naive_base - gt) * 1000.0)
    assert naive_err_mm > 15.0, f"Expected >15 mm naive hemisphere bias, got {naive_err_mm:.2f} mm"


def test_distractor_and_clutter_rejection():
    T_base_cam = _camera_pose_base()
    intr = _camera_intrinsics()
    cfg = PerceptionConfig.from_yaml(DEFAULT_PERCEPTION_CFG)

    true_center = [0.32, 0.04, 0.030]
    out_of_roi_center = [0.40, 0.72, 0.20]  # Outside roi_y_max = 0.50 m
    frame = _render_synthetic_rgbd(
        T_base_cam,
        intr,
        spheres=[
            (out_of_roi_center, 0.050, (20, 100, 250)),
            (true_center, 0.030, (30, 115, 235)),
        ],
        add_blue_bar_distractor=True,
        seed=23,
    )

    det = detect_blue_ball(frame, T_base_cam, cfg)
    assert det is not None
    err_mm = float(np.linalg.norm(det.center_base - np.asarray(true_center)) * 1000.0)
    assert err_mm < 5.0


@pytest.mark.parametrize("diameter_m", [0.045, 0.060, 0.070])
def test_auto_radius_and_known_diameter_override(diameter_m: float):
    T_base_cam = _camera_pose_base()
    intr = _camera_intrinsics()
    radius = 0.5 * diameter_m
    gt = [0.30, 0.02, radius]
    frame = _render_synthetic_rgbd(
        T_base_cam,
        intr,
        spheres=[(gt, radius, (25, 105, 240))],
        noise_sigma_m=0.0015,
        seed=31,
    )

    cfg_auto = PerceptionConfig.from_yaml(DEFAULT_PERCEPTION_CFG)
    det_auto = detect_blue_ball(frame, T_base_cam, cfg_auto)
    assert det_auto is not None
    assert abs(2.0 * det_auto.radius_m - diameter_m) < 0.005
    assert float(np.linalg.norm(det_auto.center_base - np.asarray(gt)) * 1000.0) < 5.0

    cfg_known = PerceptionConfig.from_yaml(DEFAULT_PERCEPTION_CFG)
    cfg_known.known_diameter_m = diameter_m
    det_known = detect_blue_ball(frame, T_base_cam, cfg_known)
    assert det_known is not None
    assert det_known.radius_m == pytest.approx(radius)
    assert float(np.linalg.norm(det_known.center_base - np.asarray(gt)) * 1000.0) < 3.5


def test_pose_orientation_and_pinocchio_ik_reachability():
    import roboplan.core as core
    import roboplan.simple_ik as simple_ik
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    T_id = build_ball_pose_se3(np.array([0.3, 0.1, 0.05]), "identity")
    assert np.allclose(T_id[:3, :3], np.eye(3))

    T_td = build_ball_pose_se3(np.array([0.3, 0.1, 0.05]), "top_down")
    assert np.allclose(T_td[:3, 0], [0.0, 0.0, -1.0])
    assert np.linalg.det(T_td[:3, :3]) == pytest.approx(1.0, abs=1e-9)

    share = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
    urdf_xml = subprocess.check_output(
        ["xacro", str(share / "urdf" / "rebot_arm_rs.urdf.xacro"), "hardware_interface:=mock"],
        text=True,
    )
    tmp_path = None
    try:
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
            f.write(urdf_xml)
            tmp_path = f.name
        desc = core.loadUrdfSceneDescription(tmp_path, package_paths=[get_package_prefix("rebot_arm_rs_roboplan")])
    finally:
        if tmp_path and os.path.exists(tmp_path):
            os.unlink(tmp_path)

    scene = core.Scene("rebot_arm_rs", desc)
    scene.importJointLimitsFromConfig(core.loadJointLimitsConfig(str(share / "config" / "roboplan_joint_limits.yaml")))
    scene.importSrdf((share / "config" / "rebot_arm_rs.srdf").read_text())
    group_joints = list(scene.getJointGroupInfo("arm").joint_names)
    ik = simple_ik.SimpleIk(
        scene,
        simple_ik.SimpleIkOptions(group_name="arm", max_iters=200, max_time=0.05, max_restarts=5, check_collisions=True),
    )

    for pt in ([0.24, -0.12, 0.04], [0.30, 0.0, 0.04], [0.36, 0.12, 0.04], [0.40, -0.05, 0.05]):
        T = np.asfortranarray(build_ball_pose_se3(np.asarray(pt), "top_down"), dtype=np.float64)
        yaw = float(np.arctan2(pt[1], pt[0]))
        start = core.JointConfiguration(group_joints, np.array([yaw, 1.0, 1.2, 0.5, 0.0, 0.0]))
        sol = core.JointConfiguration(group_joints, np.zeros(6))
        assert ik.solveIk(core.CartesianConfiguration("base_link", "gripper_tcp", T), start, sol), (
            f"Top-down pose unreachable at {pt}"
        )


def test_temporal_filter_depth_decoding_overlay_and_yaml(tmp_path: Path):
    T_base_cam = _camera_pose_base()
    intr = _camera_intrinsics()
    cfg = PerceptionConfig.from_yaml(DEFAULT_PERCEPTION_CFG)
    frame = _render_synthetic_rgbd(T_base_cam, intr, spheres=[([0.30, 0.0, 0.03], 0.03, (25, 110, 235))], seed=5)
    det = detect_blue_ball(frame, T_base_cam, cfg)
    assert det is not None

    # Median filter smooths jitter and resets on large jumps / timeouts.
    filt = BallPoseFilter(window=3, jump_reset_m=0.04, timeout_s=0.5)
    for i, dx in enumerate((0.000, 0.006, -0.002)):
        d_i = det
        d_i = type(det)(**{**det.__dict__, "center_base": det.center_base + np.array([dx, 0.0, 0.0]), "timestamp": 1.0 + 0.1 * i})
        out = filt.update(d_i)
    assert out.center_base[0] == pytest.approx(det.center_base[0], abs=1e-9)

    jumped = type(det)(**{**det.__dict__, "center_base": det.center_base + np.array([0.12, 0.0, 0.0]), "timestamp": 1.3})
    out_jump = filt.update(jumped)
    assert np.allclose(out_jump.center_base, jumped.center_base)

    # Depth decoding: 16UC1 mm and 32FC1 m
    d16 = np.array([[500, 1250], [0, 800]], dtype=np.uint16)
    assert np.allclose(decode_depth_image(d16.tobytes(), 2, 2, "16UC1"), [[0.5, 1.25], [0.0, 0.8]])
    d32 = np.array([[0.5, 1.25], [0.0, 0.8]], dtype=np.float32)
    assert np.allclose(decode_depth_image(d32.tobytes(), 2, 2, "32FC1"), d32)
    with pytest.raises(ValueError):
        decode_depth_image(b"\x00" * 4, 2, 2, "mono8")

    # Overlay rendering (detected and None)
    ov_det = render_detection_overlay(frame.rgb, det, T_base_cam, intr)
    ov_none = render_detection_overlay(frame.rgb, None, T_base_cam, intr)
    assert ov_det.shape == frame.rgb.shape
    assert ov_none.shape == frame.rgb.shape
    assert not np.array_equal(ov_det, frame.rgb)

    # Config YAML round-trip
    out_yaml = cfg.to_yaml(tmp_path / "perception.yaml")
    reloaded = PerceptionConfig.from_yaml(out_yaml)
    assert reloaded == cfg
