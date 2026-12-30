"""MuJoCo 4.2.0 model contract, native-jaw contact, and URDF safety tests.

Ported and adapted from PickNik Robotics' BSD-3-Clause `rebot_b601_rs_sim`
`test_model.py` and `test_config_contract.py` for this workspace.
"""

from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import mujoco
import numpy as np
import pytest

SIM_SHARE = Path(get_package_share_directory("rebot_arm_rs_sim"))
ROBOPLAN_SHARE = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
SCENE_XML = SIM_SHARE / "mujoco" / "scene.xml"
URDF_XACRO = ROBOPLAN_SHARE / "urdf" / "rebot_arm_rs.urdf.xacro"


def _expand_urdf(**mappings: str) -> ET.Element:
    cmd = ["xacro", str(URDF_XACRO)] + [f"{k}:={v}" for k, v in mappings.items()]
    xml_text = subprocess.check_output(cmd, text=True)
    return ET.fromstring(xml_text)


def _load_model() -> mujoco.MjModel:
    assert SCENE_XML.is_file(), f"Missing generated MJCF: {SCENE_XML}"
    return mujoco.MjModel.from_xml_path(str(SCENE_XML))


def _step(model: mujoco.MjModel, data: mujoco.MjData, count: int) -> None:
    for _ in range(count):
        mujoco.mj_step(model, data)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        assert not any(warning.number for warning in data.warning)


def test_mujoco_version_is_4_2():
    assert mujoco.__version__.startswith("4.2"), f"Expected MuJoCo 4.2.x, got {mujoco.__version__}"


def test_joint_and_actuator_contract():
    model = _load_model()
    source = SCENE_XML.read_text()
    assert "CERN-OHL-W-2.0" in source and "Derived from Seeed" in source

    urdf = _expand_urdf(hardware_interface="mock")
    joints = {j.get("name"): j for j in urdf.findall("joint") if j.get("type") != "fixed"}

    assert model.nq == 9 and model.nu == 7 and model.nmocap == 1
    assert model.nkey == 2 and model.key("default").qpos.shape == (model.nq,)
    assert model.ncam == 0

    for name, joint in joints.items():
        mj = model.joint(name)
        limit = joint.find("limit")
        np.testing.assert_allclose(mj.range, [float(limit.get("lower")), float(limit.get("upper"))])
        np.testing.assert_allclose(mj.axis, [float(v) for v in joint.find("axis").get("xyz").split()])

    for index in range(1, 8):
        name = f"joint{index}"
        assert model.actuator(name).trnid[0] == model.joint(name).id

    colliding = {model.geom(i).name for i in range(model.ngeom) if model.geom(i).contype[0] != 0}
    assert colliding == {"left_pad_contact", "right_pad_contact", "contact_block_geom"}
    assert all(model.eq_type == mujoco.mjtEq.mjEQ_JOINT)
    np.testing.assert_allclose(model.actuator("joint7").forcerange, [-1.0, 1.0])

    for side in ("left", "right"):
        contact = model.geom(f"{side}_pad_contact")
        assert contact.bodyid[0] == model.body(f"gripper_{side}").id

    np.testing.assert_allclose(model.key("default").qpos, 0.0)
    np.testing.assert_allclose(model.key("default").ctrl, 0.0)


@pytest.mark.parametrize("jaw", [-0.001, -0.0032596, -0.010545730590820312, -0.042, -0.120, 5.72])
def test_measured_jaw_feedback_is_inside_compiled_jaw_limits(jaw: float):
    model = _load_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    data.joint("joint7").qpos = jaw
    data.ctrl[model.actuator("joint7").id] = jaw
    for name in ("gripper_joint1", "gripper_joint2"):
        data.joint(name).qpos = 0.008 * jaw
    mujoco.mj_forward(model, data)

    assert data.joint("joint7").qpos[0] == pytest.approx(jaw)
    for name in ("joint7", "gripper_joint1", "gripper_joint2"):
        value = data.joint(name).qpos[0]
        assert model.joint(name).range[0] <= value <= model.joint(name).range[1]
    np.testing.assert_allclose(model.joint("joint7").range, [-0.15, 6.10])
    np.testing.assert_allclose(model.actuator("joint7").ctrlrange, model.joint("joint7").range)
    _step(model, data, 1000)
    assert abs(data.joint("joint7").qpos[0] - jaw) < 1e-6


def test_reset_holds_and_jaw_coupling():
    model = _load_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    initial = data.qpos.copy()
    _step(model, data, 1000)
    np.testing.assert_allclose(data.qpos, initial, atol=1e-6)
    np.testing.assert_allclose(data.qvel, 0.0, atol=1e-6)
    assert data.ncon == 0

    data.ctrl[model.actuator("joint7").id] = 1.0
    _step(model, data, 2000)
    motor = data.joint("joint7").qpos[0]
    assert abs(motor - 1.0) < 0.01
    for name in ("gripper_joint1", "gripper_joint2"):
        assert abs(data.joint(name).qpos[0] - 0.008 * motor) < 0.0001

    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    np.testing.assert_allclose(data.qpos, initial, atol=1e-12)
    np.testing.assert_allclose(data.qvel, 0.0, atol=1e-12)
    _step(model, data, 1000)
    np.testing.assert_allclose(data.qpos, initial, atol=1e-6)


def test_native_jaw_contact_blocks_motor_not_only_passive_fingers():
    model = _load_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("contact_smoke").id)
    _step(model, data, 100)
    assert data.ncon == 0, "50 mm block must fit inside the open jaws"

    force = np.zeros(6)
    peak_force = 0.0
    touched: set[str] = set()
    for index in range(2000):
        data.ctrl[model.actuator("joint7").id] = max(
            0.0, model.key("contact_smoke").ctrl[6] - index * model.opt.timestep * 1.2
        )
        _step(model, data, 1)
        for contact_index, contact in enumerate(data.contact[: data.ncon]):
            touched.update(model.geom(geom).name for geom in contact.geom)
            mujoco.mj_contactForce(model, data, contact_index, force)
            peak_force = max(peak_force, force[0])

    assert touched == {"left_pad_contact", "right_pad_contact", "contact_block_geom"}
    assert 1.0 < peak_force < 150.0
    assert data.ctrl[6] == 0.0
    # Contact must transmit to motor coordinate joint7, not only passive fingers.
    assert data.joint("joint7").qpos[0] > 2.9
    for name in ("gripper_joint1", "gripper_joint2"):
        assert abs(data.joint(name).qpos[0] - 0.008 * data.qpos[6]) < 0.0001
    assert min(contact.dist for contact in data.contact[: data.ncon]) > -0.0005

    data.ctrl[6] = model.key("contact_smoke").ctrl[6]
    _step(model, data, 1500)
    assert data.ncon == 0
    assert abs(data.qpos[6] - data.ctrl[6]) < 0.01

    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    _step(model, data, 1000)
    np.testing.assert_allclose(data.qpos, 0.0, atol=1e-6)
    assert data.ncon == 0


def test_jaw_profile_tracks_with_control_loop_slower_than_real_time():
    model = _load_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    opened = float(model.joint("joint7").range[1])
    data.joint("joint7").qpos = opened
    data.ctrl[6] = opened
    for name in ("gripper_joint1", "gripper_joint2"):
        data.joint(name).qpos = 0.008 * opened
    _step(model, data, 100)

    speed, accel, factor = 3.0, 6.0, 0.7
    ramp = speed / accel
    duration = ramp + opened / speed

    def reference(t: float) -> float:
        t = min(t, duration)
        if t < ramp:
            return opened - 0.5 * accel * t * t
        if t < duration - ramp:
            return opened - speed * (t - 0.5 * ramp)
        return 0.5 * accel * (duration - t) ** 2

    start = data.time
    peak_error = 0.0
    while data.time < start + (duration + 0.5) * factor:
        target = reference((data.time - start) / factor)
        data.ctrl[6] = target
        _step(model, data, 1)
        peak_error = max(peak_error, abs(target - data.qpos[6]))
    assert peak_error < 0.20, f"Peak jaw path error: {peak_error:.6f} rad"
    assert abs(data.qpos[6]) < 0.01


@pytest.mark.parametrize(
    "hw,expected_plugin",
    [
        ("mock", "mock_components/GenericSystem"),
        ("mujoco", "mujoco_ros2_control/MujocoSystemInterface"),
    ],
)
def test_non_real_urdf_never_includes_can_transport(hw: str, expected_plugin: str):
    urdf = _expand_urdf(hardware_interface=hw, mujoco_model=str(SCENE_XML))
    plugins = [node.text.strip() for node in urdf.findall("ros2_control/hardware/plugin")]
    assert plugins == [expected_plugin]
    assert urdf.findall("ros2_control/gpio") == []
    assert urdf.find(".//param[@name='can_interface']") is None
    assert urdf.find(".//param[@name='torque_enable']") is None
    effort_cmds = urdf.findall("ros2_control/joint/command_interface[@name='effort']")
    assert effort_cmds == []
