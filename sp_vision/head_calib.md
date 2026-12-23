# Head camera calibration

[简体中文](head_calib.zh-CN.md) · [Installation and overview](../README.md) · [Wrist guide](wrist_calib.md)

## 1. Prepare the board and connection

After installation, run the commands below from the repository root. Keep the same Bash terminal open for the remaining steps.

```bash
source .venv/bin/activate
cd sp_vision
test -e configs/head_config.json || cp configs/head_config.example.json configs/head_config.json
test -e configs/robot_profile.json || cp configs/robot_profile.example.json configs/robot_profile.json
```

Secure a flat printed checkerboard where the camera can see it and the probe can reach it. Set `board.columns` and `board.rows` in `head_config.json` to the inner-corner counts. Measure several consecutive squares along each axis, then convert the length of one square to metres and set `board.square_m`. For example, 7×10 inner corners means 8×11 squares. Replace warped or unevenly scaled boards before capture.

Set `capture.profile` and `capture.state_profile` in `head_config.json` to `robot_profile.json`. Paths inside the config are relative to the JSON file. Ensure that `robot.urdf` and `robot.model_xml` match the deployed kinematic model.

In the profile's `camera` block, set the color and joint-state topics in `color_topic` and `joint_state_topic`. Choose one backend.

| `camera.backend` | Connection settings |
|---|---|
| `bridge` | Set `bridge_host` with its port and set `bridge_path`. If authentication is required, set the environment variable named by `token_env`. |
| `ros` | Use local ROS 1 Noetic with `rospy`, `message_filters` and `sensor_msgs` available to the current Python environment. Set `ros_master_uri` and the workstation's reachable `ros_ip`. |

For ROS 2 over SSH, configure public-key login to the camera host. Set `capture.host`, `capture.ros_setup`, `capture.ros_domain_id` and optionally `capture.ssh_identity_file` in the head config. This transport uses the configured topics and bypasses the bridge. If your joint names differ, set `capture.head_joint_names` in pitch, yaw order.

Capture uses color and synchronized head joint state. The `state` command for touch validation also needs a working `tron2_env` and the actual controller's `robot.host` and `robot.port` in the profile.

## 2. Capture about 40 distinct head poses

```bash
calibrate() { sp-vision-head --config configs/head_config.json "$@"; }
fit="data/head-$(date +%Y%m%d-%H%M%S)"
intrinsics="$fit/head_intrinsics.json"
extrinsics="$fit/head_extrinsics.json"
touch_side=right

calibrate capture --session "$fit" --count 40
```

For live ROS 2 capture, use `calibrate capture --transport ros2-ssh --auto --session "$fit" --count 40` in place of the capture line above. Omit `--auto` to save manually.

Keep the board fixed. Use the existing robot controls to vary both head yaw and pitch. Cover different angles and image positions, wait for each pose to settle, and keep the full board in focus and in frame. By default, both axes need at least 0.20 rad of travel.

| Key | Action |
|---|---|
| `s` | Save a frame that passed the checks |
| `f` | Flip corner ordering so `(0,0)` stays on the same physical corner |
| `r` or Space | Acquire another frame |
| `u` or Backspace | Undo the latest save from this run |
| `q` or Esc | Quit |

Each view saves `color.png`, `corners.png` and `frame.json`, starting at `view-001/`. The image and head timestamps must meet the stricter of the two configured sync limits, both 100 ms by default. The final six views are held out by default, so vary those views as well. Views persist on early exit. The first successful save backs up any previous session in a sibling directory. Use `--append` to add views with the same fixed board, then rerun both fits.

## 3. Fit and inspect the results

```bash
calibrate intrinsics --session "$fit" --output "$intrinsics"
calibrate extrinsics --session "$fit" --intrinsics "$intrinsics" --output "$extrinsics"
```

Verify that the intrinsics pass. Check `rms_px`, `rejected_views` and `radial_monotonicity.minimum_radial_derivative`, which must be positive. For extrinsics, check `passed`, `training`, `holdout`, `outliers` and `model_consistency`. Held-out residuals show how the fit behaves at new poses.

`T_pitch_camera` maps the color optical frame into `head_pitch_Link`. To use it in the base frame, compute `T_base_pitch` from the image-synchronized head joint angles and multiply it by `T_pitch_camera`.

## 4. Choose a validation method

- With calibrated wrist results for the same robot, use [dual-camera visual validation](visual_validation.md) to check relative head-to-wrist geometry.
- For physical point error, keep the same terminal and board position, then follow [independent touch validation](touch_validation.md). This example sets `touch_side=right`. You can choose the left arm before recording the TCP.

## Troubleshooting

| Symptom | What to check |
|---|---|
| No image or no synchronized frames | Check the backend, address, topics and head joint messages. If a proxy intercepts local bridge connections, add the bridge address to `no_proxy`. |
| Corner detection fails or numbering jumps diagonally | Check corner counts, glare, blur and occlusion. Use `f` where needed before saving. |
| `insufficient head excitation` | Add poses that vary yaw and pitch together. |
| URDF/MJCF consistency check fails | Check the robot variant, head joint axes and camera mounting chain against the deployed model. |
