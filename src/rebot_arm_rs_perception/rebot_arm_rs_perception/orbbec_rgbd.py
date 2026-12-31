"""Aligned RGB-D capture helper for the Orbbec Gemini 335 via pyorbbecsdk2."""

from __future__ import annotations

import io
import time
from dataclasses import dataclass

import numpy as np
from PIL import Image as PILImage


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera intrinsics for the aligned color optical frame."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def to_dict(self) -> dict[str, float | int]:
        return {
            "width": int(self.width),
            "height": int(self.height),
            "fx": float(self.fx),
            "fy": float(self.fy),
            "cx": float(self.cx),
            "cy": float(self.cy),
        }

    @classmethod
    def from_dict(cls, data: dict) -> CameraIntrinsics:
        return cls(
            width=int(data["width"]),
            height=int(data["height"]),
            fx=float(data["fx"]),
            fy=float(data["fy"]),
            cx=float(data["cx"]),
            cy=float(data["cy"]),
        )


@dataclass
class RgbdFrame:
    """Depth-aligned-to-color frame in the color optical frame (+X right, +Y down, +Z forward)."""

    rgb: np.ndarray  # (H, W, 3) uint8
    depth_m: np.ndarray  # (H, W) float32, meters, 0.0 = invalid
    intrinsics: CameraIntrinsics
    timestamp: float


def backproject_rgbd(
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
    rgb: np.ndarray | None = None,
    stride: int = 1,
    min_depth: float = 0.25,
    max_depth: float = 2.0,
) -> tuple[np.ndarray, np.ndarray | None]:
    """Back-project aligned depth (meters) into 3D points in the color optical frame."""
    step = max(1, int(stride))
    d = depth_m[::step, ::step]
    h, w = d.shape

    u = (np.arange(w, dtype=np.float32) * step)[None, :]
    v = (np.arange(h, dtype=np.float32) * step)[:, None]

    valid = np.isfinite(d) & (d >= min_depth) & (d <= max_depth)
    if not np.any(valid):
        empty_pts = np.empty((0, 3), dtype=np.float32)
        empty_rgb = np.empty((0, 3), dtype=np.uint8) if rgb is not None else None
        return empty_pts, empty_rgb

    z = d[valid]
    uu = np.broadcast_to(u, (h, w))[valid]
    vv = np.broadcast_to(v, (h, w))[valid]
    x = (uu - intrinsics.cx) * z / intrinsics.fx
    y = (vv - intrinsics.cy) * z / intrinsics.fy
    pts = np.stack((x, y, z), axis=-1).astype(np.float32, copy=False)

    colors = None
    if rgb is not None:
        colors = rgb[::step, ::step][valid].astype(np.uint8, copy=False)
    return pts, colors


def _decode_color_frame(ob, frame, convert_filter) -> np.ndarray | None:
    fmt = frame.get_format()
    w, h = frame.get_width(), frame.get_height()
    raw = bytes(frame.get_data())

    if fmt == ob.OBFormat.RGB:
        return np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3)).copy()
    if fmt == ob.OBFormat.BGR:
        return np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3))[:, :, ::-1].copy()
    if fmt == ob.OBFormat.MJPG:
        return np.asarray(PILImage.open(io.BytesIO(raw)).convert("RGB"))

    conv_map = {
        ob.OBFormat.YUYV: getattr(ob.OBConvertFormat, "YUYV_TO_RGB", None),
        ob.OBFormat.UYVY: getattr(ob.OBConvertFormat, "UYVY_TO_RGB", None),
        ob.OBFormat.I420: getattr(ob.OBConvertFormat, "I420_TO_RGB", None),
    }
    conv = conv_map.get(fmt)
    if conv is None:
        raise RuntimeError(f"unsupported Orbbec color format: {fmt}")
    convert_filter.set_format_convert_format(conv)
    out = convert_filter.process(frame)
    if out is None:
        return None
    out_video = out.as_video_frame()
    return np.frombuffer(bytes(out_video.get_data()), dtype=np.uint8).reshape((h, w, 3)).copy()


class OrbbecRgbdCamera:
    """Single-owner pyorbbecsdk2 aligned RGB-D stream for the Orbbec Gemini 335."""

    def __init__(self, width: int = 640, height: int = 480, fps: int = 30):
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self._ob = None
        self._pipeline = None
        self._align_filter = None
        self._convert_filter = None
        self.intrinsics: CameraIntrinsics | None = None

    def start(self) -> CameraIntrinsics:
        import pyorbbecsdk as ob

        self._ob = ob
        pipeline = ob.Pipeline()
        config = ob.Config()

        color_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
        depth_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR)

        color_profile = self._pick_profile(
            color_profiles,
            self.width,
            self.height,
            (ob.OBFormat.RGB, ob.OBFormat.MJPG, ob.OBFormat.YUYV),
            (self.fps, 30, 15),
        )
        depth_profile = self._pick_profile(
            depth_profiles,
            self.width,
            self.height,
            (ob.OBFormat.Y16,),
            (self.fps, 30, 15),
        )

        config.enable_stream(color_profile)
        config.enable_stream(depth_profile)
        pipeline.start(config)

        intr = color_profile.as_video_stream_profile().get_intrinsic()
        self.intrinsics = CameraIntrinsics(
            width=int(intr.width),
            height=int(intr.height),
            fx=float(intr.fx),
            fy=float(intr.fy),
            cx=float(intr.cx),
            cy=float(intr.cy),
        )
        self._pipeline = pipeline
        self._align_filter = ob.AlignFilter(ob.OBStreamType.COLOR_STREAM)
        self._convert_filter = ob.FormatConvertFilter()
        return self.intrinsics

    @staticmethod
    def _pick_profile(profile_list, width: int, height: int, formats: tuple, fps_candidates: tuple):
        seen_fps: list[int] = []
        for f in fps_candidates:
            if f not in seen_fps:
                seen_fps.append(f)
        for fmt in formats:
            for fps in seen_fps:
                try:
                    return profile_list.get_video_stream_profile(width, height, fmt, fps)
                except Exception:
                    pass
        return profile_list.get_default_video_stream_profile()

    def stop(self) -> None:
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            self._pipeline = None
        self._align_filter = None
        self._convert_filter = None

    def __enter__(self) -> OrbbecRgbdCamera:
        self.start()
        return self

    def __exit__(self, *_exc) -> None:
        self.stop()

    def grab(self, timeout_ms: int = 300) -> RgbdFrame | None:
        if self._pipeline is None or self._align_filter is None or self.intrinsics is None:
            raise RuntimeError("OrbbecRgbdCamera is not started")

        frames = self._pipeline.wait_for_frames(timeout_ms)
        if frames is None:
            return None
        aligned = self._align_filter.process(frames)
        if aligned is None:
            return None
        afs = aligned.as_frame_set()
        color_frame = afs.get_color_frame()
        depth_frame = afs.get_depth_frame()
        if color_frame is None or depth_frame is None:
            return None

        rgb = _decode_color_frame(self._ob, color_frame, self._convert_filter)
        if rgb is None:
            return None

        dh, dw = depth_frame.get_height(), depth_frame.get_width()
        depth_scale_m = float(depth_frame.get_depth_scale()) * 1e-3
        raw_depth = np.frombuffer(bytes(depth_frame.get_data()), dtype=np.uint16).reshape((dh, dw))
        depth_m = raw_depth.astype(np.float32) * depth_scale_m
        if depth_m.shape[:2] != rgb.shape[:2]:
            return None

        return RgbdFrame(
            rgb=rgb,
            depth_m=depth_m,
            intrinsics=self.intrinsics,
            timestamp=time.monotonic(),
        )

    def capture_median_depth(
        self,
        n_frames: int = 15,
        timeout_ms: int = 300,
        min_depth: float = 0.25,
        max_depth: float = 2.0,
        min_valid_fraction: float = 0.3,
    ) -> RgbdFrame:
        """Capture `n_frames` aligned depth frames on a stationary scene and take per-pixel median."""
        depths: list[np.ndarray] = []
        last_rgb: np.ndarray | None = None
        deadline = time.monotonic() + max(4.0, n_frames * 0.25)

        while len(depths) < n_frames and time.monotonic() < deadline:
            frame = self.grab(timeout_ms=timeout_ms)
            if frame is None:
                continue
            d = frame.depth_m.copy()
            d[(d < min_depth) | (d > max_depth)] = np.nan
            depths.append(d)
            last_rgb = frame.rgb

        if not depths or last_rgb is None or self.intrinsics is None:
            raise RuntimeError("Failed to capture aligned RGB-D frames from Orbbec camera")

        stack = np.stack(depths, axis=0)
        valid_counts = np.sum(np.isfinite(stack), axis=0)
        min_count = max(1, int(np.ceil(len(depths) * min_valid_fraction)))

        # Only compute nanmedian on pixels with sufficient valid observations to avoid empty-slice warnings.
        mask = valid_counts >= min_count
        median_depth = np.zeros(stack.shape[1:], dtype=np.float32)
        if np.any(mask):
            median_depth[mask] = np.nanmedian(stack[:, mask], axis=0).astype(np.float32)

        return RgbdFrame(
            rgb=last_rgb,
            depth_m=median_depth,
            intrinsics=self.intrinsics,
            timestamp=time.monotonic(),
        )
