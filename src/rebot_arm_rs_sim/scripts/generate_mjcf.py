#!/usr/bin/env python3
"""Generate the reBot Arm B601-RS MuJoCo 4 MJCF scene from its expanded URDF.

Adapted from PickNik Robotics' BSD-3-Clause `rebot_b601_rs_sim` model pipeline
(`generate_model.py` + `add_contact_fixture.py` in PickNikRobotics/moveit_pro_rebot_ws):
- Retains exact body transforms, PickNik nominal inertias, joint axes, limits,
  reBot-tuned position actuators, gravcomp="1", and inverse jaw equalities
  (`joint7 = 125 * gripper_joint{1,2}`) so pad contact transmits back to joint7.
- Adapted for this repo's `rebot_arm_rs.urdf.xacro` (root `base_link`, fixed
  child `visual_component` links, `official_parallel_gripper/pla_{side}.STL`).
- Resolves `package://rebot_arm_rs_roboplan/meshes/...` URIs via `<compiler meshdir="..."/>`
  so `mujoco_ros2_control`, Python `mujoco` 4.2.0, `simulate`, and `mujoco_studio`
  load `scene.xml` natively with zero proprietary URI plugin.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco

# PickNik rebot_b601_rs_sim actuator gains (kp, kv) for joint1..joint7.
ACTUATOR_GAINS = [
    (50, 3),
    (150, 10),
    (150, 10),
    (50, 5),
    (50, 4),
    (50, 4),
    (12, 0.05),
]

EXPECTED_JOINT_ORDER = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7",
    "gripper_joint1",
    "gripper_joint2",
]

# Raised arm pose (PickNik) + conservative open jaw matching repo SRDF/Viser (5.0 rad).
CONTACT_SMOKE_ARM_Q = [0.0, 0.65, 0.85, 0.3, 0.0, 0.0]
CONTACT_SMOKE_JAW_Q = 5.0
PARKED_BLOCK_POS = "0.7 -0.5 0.05"
PACKAGE_MESH_PREFIX = "package://rebot_arm_rs_roboplan/meshes/"


def _is_zero_vec(text: str | None) -> bool:
    if not text:
        return True
    return all(float(v) == 0.0 for v in text.split())


def _resolve_mesh_relpath(uri: str) -> str:
    if not uri.startswith(PACKAGE_MESH_PREFIX):
        raise ValueError(f"Expected mesh URI starting with {PACKAGE_MESH_PREFIX!r}, got {uri!r}")
    return uri[len(PACKAGE_MESH_PREFIX):]


def _visual_rgba(visual: ET.Element, top_materials: dict[str, str]) -> str | None:
    mat = visual.find("material")
    if mat is None:
        return None
    color = mat.find("color")
    if color is not None and color.get("rgba"):
        return color.get("rgba")
    name = mat.get("name")
    return top_materials.get(name) if name else None


def _add_visual_geom(
    body_el: ET.Element,
    assets_el: ET.Element,
    mesh_prefix: str,
    visual: ET.Element,
    idx: int,
    top_materials: dict[str, str],
) -> None:
    mesh = visual.find("geometry/mesh")
    if mesh is None:
        raise ValueError(f"Visual under {mesh_prefix} must use a mesh geometry")
    rel_file = _resolve_mesh_relpath(mesh.get("filename", ""))
    mesh_name = f"{mesh_prefix}_visual_{idx}"
    ET.SubElement(
        assets_el,
        "mesh",
        name=mesh_name,
        file=rel_file,
        scale=mesh.get("scale", "1 1 1"),
    )
    attrs = {
        "type": "mesh",
        "mesh": mesh_name,
        "contype": "0",
        "conaffinity": "0",
        "density": "0",
    }
    vo = visual.find("origin")
    if vo is not None:
        attrs.update(pos=vo.get("xyz", "0 0 0"), euler=vo.get("rpy", "0 0 0"))
    rgba = _visual_rgba(visual, top_materials)
    if rgba:
        attrs["rgba"] = rgba
    ET.SubElement(body_el, "geom", **attrs)


def generate(urdf_path: Path, output_path: Path, mesh_dir: Path) -> None:
    robot = ET.parse(urdf_path).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = robot.findall("joint")
    children_by_parent: dict[str, list[ET.Element]] = {}
    child_links: set[str] = set()
    for joint in joints:
        parent_name = joint.find("parent").get("link")
        child_name = joint.find("child").get("link")
        children_by_parent.setdefault(parent_name, []).append(joint)
        child_links.add(child_name)

    root_links = [name for name in links if name not in child_links]
    if "base_link" not in links:
        raise ValueError("URDF does not contain 'base_link'")
    start_link = "base_link" if "base_link" in root_links else root_links[0]

    top_materials = {
        m.get("name"): m.find("color").get("rgba")
        for m in robot.findall("material")
        if m.find("color") is not None and m.find("color").get("rgba")
    }

    def subtree_has_mimic(link_name: str) -> bool:
        for j in children_by_parent.get(link_name, []):
            if j.find("mimic") is not None or subtree_has_mimic(j.find("child").get("link")):
                return True
        return False

    def is_visual_only_fixed_leaf(joint: ET.Element) -> bool:
        if joint.get("type") != "fixed":
            return False
        child_name = joint.find("child").get("link")
        child_link = links[child_name]
        if child_link.find("inertial") is not None:
            return False
        if children_by_parent.get(child_name):
            return False
        origin = joint.find("origin")
        if origin is not None and not (
            _is_zero_vec(origin.get("xyz")) and _is_zero_vec(origin.get("rpy"))
        ):
            return False
        return len(child_link.findall("visual")) > 0

    model = ET.Element("mujoco", model="rebot_arm_rs")
    model.append(
        ET.Comment(
            " Derived from Seeed reBot-DevArm (CERN-OHL-W-2.0) and PickNik Robotics "
            "rebot_b601_rs_sim (BSD-3-Clause): generated from rebot_arm_rs.urdf.xacro "
            "with free-space dynamics, inverse native-jaw coupling, and an isolated "
            "PLA-pad contact fixture. Stock meshes are referenced unmodified; see LICENSES/. "
        )
    )
    ET.SubElement(
        model,
        "compiler",
        angle="radian",
        eulerseq="XYZ",
        autolimits="true",
        meshdir=str(mesh_dir.resolve()),
    )
    ET.SubElement(model, "option", timestep="0.003", integrator="implicitfast")
    ET.SubElement(model, "statistic", center="0 0 0.25", extent="0.8")

    visual_el = ET.SubElement(model, "visual")
    ET.SubElement(visual_el, "headlight", diffuse="0.6 0.6 0.6", ambient="0.25 0.25 0.25", specular="0.1 0.1 0.1")
    ET.SubElement(visual_el, "rgba", haze="0.15 0.25 0.35 1")
    ET.SubElement(visual_el, "global", azimuth="135", elevation="-25")

    assets = ET.SubElement(model, "asset")
    ET.SubElement(
        assets,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1="0.24 0.32 0.42",
        rgb2="0.06 0.08 0.12",
        width="512",
        height="3072",
    )
    ET.SubElement(
        assets,
        "texture",
        type="2d",
        name="groundplane",
        builtin="checker",
        mark="edge",
        rgb1="0.18 0.21 0.26",
        rgb2="0.12 0.14 0.18",
        markrgb="0.45 0.50 0.58",
        width="300",
        height="300",
    )
    ET.SubElement(
        assets,
        "material",
        name="groundplane",
        texture="groundplane",
        texuniform="true",
        texrepeat="6 6",
        reflectance="0.15",
    )

    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "light", pos="0 -1.2 2.2", dir="0 0.4 -1", directional="true")
    ET.SubElement(
        world,
        "geom",
        name="floor",
        type="plane",
        pos="0 0 0",
        size="0 0 0.05",
        material="groundplane",
        contype="0",
        conaffinity="0",
    )

    actuator = ET.SubElement(model, "actuator")
    equality = ET.SubElement(model, "equality")
    order: list[str] = []

    def add_body(parent_el: ET.Element, link_name: str, incoming_joint: ET.Element | None) -> None:
        link = links[link_name]
        attrs = {"name": link_name, "gravcomp": "1"}
        if incoming_joint is not None:
            origin = incoming_joint.find("origin")
            if origin is not None:
                attrs.update(pos=origin.get("xyz", "0 0 0"), euler=origin.get("rpy", "0 0 0"))
        node = ET.SubElement(parent_el, "body", **attrs)

        # Geometry-free joint7 motor coordinate: use safe minimum inertia (PickNik)
        # instead of URDF's 1e-12 placeholder so MuJoCo 4 compiles without warnings.
        inertial = link.find("inertial")
        if incoming_joint is not None and incoming_joint.get("name") == "joint7":
            ET.SubElement(
                node,
                "inertial",
                pos="0 0 0",
                mass="0.001",
                diaginertia="0.000001 0.000001 0.000001",
            )
        elif inertial is not None:
            inertia = inertial.find("inertia")
            io = inertial.find("origin")
            iattrs = {"mass": inertial.find("mass").get("value")}
            if io is not None:
                if not _is_zero_vec(io.get("rpy")):
                    raise ValueError(f"Rotated inertial frame on {link_name} is not supported")
                iattrs["pos"] = io.get("xyz", "0 0 0")
            iattrs["fullinertia"] = " ".join(
                inertia.get(k) for k in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]
            )
            ET.SubElement(node, "inertial", **iattrs)

        if incoming_joint is not None and incoming_joint.get("type") != "fixed":
            jname = incoming_joint.get("name")
            order.append(jname)
            limit = incoming_joint.find("limit")
            axis = incoming_joint.find("axis")
            ja = {
                "name": jname,
                "type": "slide" if incoming_joint.get("type") == "prismatic" else "hinge",
                "axis": axis.get("xyz"),
                "range": f"{limit.get('lower')} {limit.get('upper')}",
            }
            if jname.startswith("joint"):
                idx = int(jname[5:]) - 1
                kp, kd = ACTUATOR_GAINS[idx]
                ja.update(
                    armature="0.05" if idx < 3 else "0.002" if idx == 6 else "0.01",
                    damping="1" if idx < 3 else "0.02" if idx == 6 else "0.2",
                )
                # Bound simulated jaw squeeze to +/-1 Nm (URDF +/-14 Nm crushes soft contact).
                effort = 1.0 if idx == 6 else float(limit.get("effort"))
                ET.SubElement(
                    actuator,
                    "position",
                    name=jname,
                    joint=jname,
                    kp=str(kp),
                    kv=str(kd),
                    ctrlrange=ja["range"],
                    forcerange=f"{-effort:g} {effort:g}",
                )
            else:
                ja["damping"] = "0.5"
                mimic = incoming_joint.find("mimic")
                if mimic is None:
                    raise ValueError(f"Expected mimic tag on passive joint {jname!r}")
                mult = float(mimic.get("multiplier", "1"))
                offset = float(mimic.get("offset", "0"))
                # Inverse equality (`joint7 = 125 * gripper_joint`) expresses residual in
                # motor radians so finger pad contact transmits back to joint7.
                ET.SubElement(
                    equality,
                    "joint",
                    joint1=mimic.get("joint"),
                    joint2=jname,
                    polycoef=f"{-offset / mult:g} {1.0 / mult:g} 0 0 0",
                )
            ET.SubElement(node, "joint", **ja)

        if link_name == "gripper_end":
            ET.SubElement(node, "site", name="gripper_tcp", pos="0 0 0", size="0.005")

        # Direct visuals on this link
        for idx, visual in enumerate(link.findall("visual")):
            _add_visual_geom(node, assets, link_name, visual, idx, top_materials)

        # Fold identity-origin visual-only fixed child links onto this body; recurse others.
        children = children_by_parent.get(link_name, [])
        remaining: list[ET.Element] = []
        for child_joint in children:
            if is_visual_only_fixed_leaf(child_joint):
                child_link_name = child_joint.find("child").get("link")
                for idx, visual in enumerate(links[child_link_name].findall("visual")):
                    _add_visual_geom(node, assets, child_link_name, visual, idx, top_materials)
            else:
                remaining.append(child_joint)

        # Order actuated joints (joint1..joint7) before passive mimic jaws.
        remaining.sort(
            key=lambda j: (
                j.find("mimic") is not None or subtree_has_mimic(j.find("child").get("link")),
                j.get("name", ""),
            )
        )
        for child_joint in remaining:
            add_body(node, child_joint.find("child").get("link"), child_joint)

    add_body(world, start_link, None)

    if order != EXPECTED_JOINT_ORDER:
        raise RuntimeError(f"Unexpected joint order {order!r}; expected {EXPECTED_JOINT_ORDER!r}")

    # Add isolated native PLA-pad contact fixture (PickNik rebot_b601_rs_sim).
    asset_files = {mesh.get("name"): mesh.get("file") for mesh in assets.findall("mesh")}
    for side in ("left", "right"):
        finger = model.find(f".//body[@name='gripper_{side}']")
        if finger is None:
            raise RuntimeError(f"Missing body 'gripper_{side}'")
        pad = next(
            (
                geom
                for geom in finger.findall("geom")
                if asset_files.get(geom.get("mesh", ""), "").endswith(f"/pla_{side}.STL")
            ),
            None,
        )
        if pad is None:
            raise RuntimeError(f"Missing PLA pad visual mesh for gripper_{side}")
        ET.SubElement(
            finger,
            "geom",
            name=f"{side}_pad_contact",
            type="mesh",
            mesh=pad.get("mesh"),
            pos=pad.get("pos", "0 0 0"),
            euler=pad.get("euler", "0 0 0"),
            density="0",
            group="3",
            contype="1",
            conaffinity="2",
            friction="1 0.005 0.0001",
            solimp="0.999 0.999 0.001",
        )

    block = ET.SubElement(world, "body", name="contact_block", mocap="true", pos=PARKED_BLOCK_POS)
    ET.SubElement(
        block,
        "geom",
        name="contact_block_geom",
        type="box",
        size="0.025 0.025 0.025",
        contype="2",
        conaffinity="1",
        rgba="0.15 0.42 0.85 1",
        solimp="0.999 0.999 0.001",
    )

    keyframe = ET.SubElement(model, "keyframe")
    ET.SubElement(
        keyframe,
        "key",
        name="default",
        qpos=" ".join("0" for _ in order),
        ctrl="0 0 0 0 0 0 0",
        mpos=PARKED_BLOCK_POS,
        mquat="1 0 0 0",
    )

    # Compute exact contact_smoke block pose via compiled MuJoCo 4 kinematics.
    mj_model = mujoco.MjModel.from_xml_string(ET.tostring(model, encoding="unicode"))
    mj_data = mujoco.MjData(mj_model)
    for i, val in enumerate(CONTACT_SMOKE_ARM_Q, start=1):
        name = f"joint{i}"
        mj_data.joint(name).qpos = val
        mj_data.ctrl[mj_model.actuator(name).id] = val
    mj_data.joint("joint7").qpos = CONTACT_SMOKE_JAW_Q
    mj_data.ctrl[mj_model.actuator("joint7").id] = CONTACT_SMOKE_JAW_Q
    for jaw in ("gripper_joint1", "gripper_joint2"):
        mj_data.joint(jaw).qpos = 0.008 * CONTACT_SMOKE_JAW_Q
    mujoco.mj_forward(mj_model, mj_data)

    tip = mj_data.body("gripper_end")
    block_center = tip.xpos - 0.01 * tip.xmat.reshape(3, 3)[:, 0]
    ET.SubElement(
        keyframe,
        "key",
        name="contact_smoke",
        qpos=" ".join(f"{v:.12g}" for v in mj_data.qpos),
        ctrl=" ".join(f"{v:.12g}" for v in mj_data.ctrl),
        mpos=" ".join(f"{v:.12g}" for v in block_center),
        mquat=" ".join(f"{v:.12g}" for v in tip.xquat),
    )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(model, space="  ")
    ET.ElementTree(model).write(output_path, encoding="unicode", xml_declaration=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mesh-dir", type=Path, required=True)
    args = parser.parse_args()
    generate(args.urdf, args.output, args.mesh_dir)


if __name__ == "__main__":
    main()
