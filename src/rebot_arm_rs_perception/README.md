# `rebot_arm_rs_perception`

Dedicated ROS 2 Orbbec Gemini 335 RGB-D camera driver and classical blue-ball 3D perception package for the Seeed reBot Arm B601-RS.

## Nodes & Topics

### `orbbec_camera_node` (sole USB owner)
Streams aligned 640×480 RGB-D from the Orbbec Gemini 335 via `pyorbbecsdk2` (`orbbec_rgbd.py`) and publishes:
- `/camera/color/image_raw` (`sensor_msgs/Image`, `rgb8`, `gemini_color_optical_frame`)
- `/camera/depth/image_raw` (`sensor_msgs/Image`, `16UC1` millimeters, aligned to color)
- `/camera/color/camera_info` (`sensor_msgs/CameraInfo`)
- `/tf_static` (`base_link` → `gemini_color_optical_frame`, loaded from `rebot_arm_rs_roboplan/config/camera_extrinsics.yaml`)

Stop `orbbec_camera_node` / `roboplan-viser` before running `pixi run calibrate-camera`, since only one OS process may open the Orbbec USB device.

### `ball_perception_node`
Pure ROS 2 subscriber (zero USB access) using `ball_perception.py` (HSV blue segmentation → morphology/circularity filtering → eroded front-cap backprojection → 3-DOF radius-compensated sphere center fit → `base_link` workspace ROI → 5-frame rolling median):
- `/perception/ball_pose` (`geometry_msgs/PoseStamped`, `base_link`, true 3D center + top-down `gripper_tcp` orientation `+X_tcp = -Z_base`)
- `/perception/ball_marker` (`visualization_msgs/Marker`, translucent blue sphere sized to estimated diameter)
- `/perception/debug_image` (`sensor_msgs/Image`, `rgb8` annotated preview; rendered on demand when subscribed)

## Usage

```bash
pixi run perception                      # orbbec_camera_node + ball_perception_node
pixi run perception rviz:=true           # also open RViz
pixi run test-perception                 # offline synthetic RGB-D + Pinocchio IK pytest suite
```

Tune HSV thresholds live without restarting:

```bash
pixi run bash -c "source install/setup.bash && ros2 param set /ball_perception_node hsv_s_min 70"
```

Persist final thresholds in `config/perception.yaml`.
