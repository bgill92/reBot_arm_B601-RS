"""Backward-compatible re-export of Orbbec RGB-D helpers from rebot_arm_rs_perception."""

from rebot_arm_rs_perception.orbbec_rgbd import (  # noqa: F401
    CameraIntrinsics,
    OrbbecRgbdCamera,
    RgbdFrame,
    backproject_rgbd,
)
