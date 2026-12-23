# Wrist camera calibration

[简体中文](wrist_calib.zh-CN.md) · [Installation and overview](../README.md) · [Head guide](head_calib.md)

## 1. Choose a side and configure the connection

After installation, run these commands from the repository root. Set `wrist_side=right` for the right wrist. Keep the same Bash terminal open for the remaining steps.

```bash
source .venv/bin/activate
cd sp_vision
wrist_side=left
case "$wrist_side" in
  left) config_name=wrist_left_config ;;
  right) config_name=wrist_config ;;
esac
test -e "configs/$config_name.json" || cp "configs/$config_name.example.json" "configs/$config_name.json"
test -e configs/robot_profile.json || cp configs/robot_profile.example.json configs/robot_profile.json
```

Use a flat printed checkerboard. Count its inner corners and measure the square length in metres. Set `board.columns`, `board.rows` and `board.square_m` in the camera config. Use separate configs and sessions for each side.

| Field | Left wrist | Right wrist |
|---|---|---|
| `robot.mount_link` | `wrist_roll_L_Link` | `wrist_roll_R_Link` |
| `robot.camera_frame` | `left_wrist_camera_color_optical_frame` | `right_wrist_camera_color_optical_frame` |
| `capture.color_topic` | `/camera/left/color/image_resized/compressed` | `/camera/right/color/image_resized/compressed` |
| ROS image `frame_id` | `left_color_optical_frame` | `right_color_optical_frame` |

Set `capture.host` (SSH user and host), `capture.ros_setup`, `capture.ros_domain_id` and `capture.joint_topic`. The camera host needs ROS 2 Foxy and SSH public-key login. To select a key, set `capture.ssh_identity_file`, for example `~/.ssh/id_ed25519`. Paths inside the config are relative to the JSON file.

For controller comparison and touch validation, set the actual controller's `robot.host` and `robot.port` in `robot_profile.json`, set the wrist config's `capture.state_profile` to that file, and make a compatible `tron2_env` available.

## 2. Verify the image and joint mapping with probe

Let both arms settle, then run the command with the selected camera config. A checkerboard is optional for this check.

```bash
calibrate() { sp-vision-wrist --config "configs/$config_name.json" "$@"; }
fit="data/$wrist_side-wrist-$(date +%Y%m%d-%H%M%S)"
intrinsics="$fit/wrist_intrinsics.json"
extrinsics="$fit/wrist_extrinsics.json"
touch_side="$wrist_side"

calibrate probe --output "$fit/state-probe.json"
```

- Open `state-probe.png` and confirm the camera side. Check `camera_frame_id`, `state_skew_ms` (default limit 100 ms) and the 14 mapped joint angles in the JSON.
- When `mapping_check.available` is true, a pass means both the controller's motion during the sample and the ROS 2 to controller differences were within 0.005 rad. If the check is unavailable, check `tron2_env` and the state profile.
- ROS 2 capture records both arms' named joints. The wrist extrinsics use the selected side's seven joints. If mapping fails, check joint names, order and whether the arms were stationary.

## 3. Capture and fit

Keep the full board fixed. Use the existing robot controls to vary the selected arm pose. Cover different image positions, distances and tilt angles. Rotate the wrist around at least two nonparallel axes. The default minimum orientation span is 20°. Keep image resolution and scaling fixed.

```bash
calibrate capture --auto --session "$fit" --count 40
calibrate intrinsics --session "$fit" --output "$intrinsics"
calibrate extrinsics --session "$fit" --intrinsics "$intrinsics" --output "$extrinsics"
```

The `--auto` option saves settled, distinct poses. Omit it for manual capture. Press `s` to save, `u` or Backspace to undo, `f` to flip corner order, `r` or Space to reacquire, and `q` or Esc to quit. Wait for the arm to settle before saving. Check `view-*/corners.png` to ensure `(0,0)` marks the same physical corner. The first successful save backs up any previous session in a sibling directory. Use `--append` to add views, then rerun both fits.

Add `--fit-joint-offset proximal_roll` to the extrinsics command to estimate a shoulder-roll offset from training views only. Apply the saved `joint_compensation` once to measured joints during forward kinematics. Every held-out view must pass.

Verify that both fits report `passed: true`. For intrinsics, inspect `rms_px` and the minimum radial derivative. For extrinsics, inspect `training`, `holdout`, `outliers` and `calibrated_from_nominal`. The result kind is `sp_vision_left_wrist_extrinsics` or `sp_vision_right_wrist_extrinsics`. `T_wrist_roll_camera` maps that camera into its own roll link. To express it in the base frame, compose it with the image-synchronized pose of that link.

## 4. Choose a validation method

- With calibrated head results for the same robot, use [dual-camera visual validation](visual_validation.md) to check relative wrist-to-head geometry.
- For physical point error, keep the same terminal and follow [independent touch validation](touch_validation.md). This example uses the camera-side arm and the parameters from this session.

## Troubleshooting

| Symptom | What to check |
|---|---|
| SSH login fails or tries too many keys | Confirm that the public key is authorized on the host. Set `capture.ssh_identity_file` to choose one key. |
| `probe` finds no synchronized image | Check the side, color topic, image frame ID, ROS environment, domain and joint timestamps. |
| Wrist orientation span is insufficient or almost single-axis | Add tilted poses about different axes, including in the held-out views. |
| Parameters and images do not match | Check the camera side, config, color topic, resolution and result session. |
