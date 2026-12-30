#!/usr/bin/env python3
"""Controller-safe MuJoCo keyframe reset for rebot_arm_rs_sim.

Deactivates active command controllers (leaving joint_state_broadcaster active),
calls /mujoco_ros2_control_node/reset_world for the requested keyframe, and
always restores the previously active controllers so the robot does not snap
back to its pre-reset command target.
"""

from __future__ import annotations

import argparse
import sys

from controller_manager_msgs.srv import ListControllers, SwitchController
from mujoco_ros2_control_msgs.srv import ResetWorld
import rclpy
from rclpy.node import Node


class SimResetter(Node):
    def __init__(self) -> None:
        super().__init__("rebot_sim_reset")
        self._list_client = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self._switch_client = self.create_client(SwitchController, "/controller_manager/switch_controller")
        self._reset_client = self.create_client(ResetWorld, "/mujoco_ros2_control_node/reset_world")

    def _call(self, client, request, timeout_sec: float = 10.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f"Service {client.srv_name!r} unavailable (is `pixi run sim` running?)")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done():
            raise RuntimeError(f"Timed out calling {client.srv_name!r}")
        return future.result()

    def _switch(self, activate: list[str], deactivate: list[str]) -> None:
        if not activate and not deactivate:
            return
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.STRICT
        res = self._call(self._switch_client, req)
        if not res.ok:
            raise RuntimeError(f"switch_controller failed (activate={activate}, deactivate={deactivate})")

    def reset(self, keyframe: str) -> None:
        listed = self._call(self._list_client, ListControllers.Request())
        active_cmd = [
            c.name
            for c in listed.controller
            if c.state == "active" and c.name != "joint_state_broadcaster"
        ]
        self._switch(activate=[], deactivate=active_cmd)
        reset_err: Exception | None = None
        try:
            req = ResetWorld.Request()
            req.keyframe = keyframe
            res = self._call(self._reset_client, req)
            if not res.success:
                reset_err = RuntimeError(f"reset_world({keyframe!r}) failed: {res.message}")
            else:
                self.get_logger().info(f"Reset MuJoCo simulation to keyframe {keyframe!r}: {res.message}")
        finally:
            try:
                self._switch(activate=active_cmd, deactivate=[])
            except Exception as restore_err:
                if reset_err is None:
                    raise
                self.get_logger().error(f"Failed to restore controllers {active_cmd}: {restore_err}")
        if reset_err is not None:
            raise reset_err


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "keyframe",
        nargs="?",
        default="default",
        help="Named MJCF keyframe to reset to (default: 'default'; e.g. 'contact_smoke')",
    )
    args = parser.parse_args()

    rclpy.init()
    node = SimResetter()
    try:
        node.reset(args.keyframe)
        return 0
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
