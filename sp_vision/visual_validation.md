# Dual-camera visual validation

[简体中文](visual_validation.zh-CN.md) · [Head calibration](head_calib.md) · [Wrist calibration](wrist_calib.md) · [Independent touch validation](touch_validation.md)

`sp-vision-visual` checks **relative geometric consistency** between the head and selected wrist cameras. Use `board-check` for a validation report. The optional `live` mode draws the predicted wrist-camera optical center and axes on the head RGB image for diagnosis. The tool reads images and measured joints.

## 1. Select two calibration pairs

In Bash, start in `sp_vision/` after installation. Replace the session paths below with your passing results and set `wrist_side=right` if needed. If already installed, rerun `bash scripts/install.sh` from the repository root to install the new command.

```bash
wrist_side=left
head_fit=data/head-YYYYMMDD-HHMMSS
wrist_fit="data/$wrist_side-wrist-YYYYMMDD-HHMMSS"
head_config=configs/head_config.json
case "$wrist_side" in
  left) wrist_config=configs/wrist_left_config.json ;;
  right) wrist_config=configs/wrist_config.json ;;
esac
visual=(sp-vision-visual --head-config "$head_config" --wrist-config "$wrist_config"
  --head-intrinsics "$head_fit/head_intrinsics.json"
  --head-extrinsics "$head_fit/head_extrinsics.json"
  --wrist-intrinsics "$wrist_fit/wrist_intrinsics.json"
  --wrist-extrinsics "$wrist_fit/wrist_extrinsics.json")
check="data/visual-$wrist_side-$(date +%Y%m%d-%H%M%S)"
```

Use the same robot and base-frame convention, and match each camera's calibrated image dimensions. Set a new output directory for each run to keep earlier reports and images.

## 2. Capture the same fixed checkerboard

Fix the board where both cameras can see every inner corner. Keep the board and robot base fixed throughout capture. Each image uses its own synchronized joint feedback. Enter the actual board dimensions in place of these examples.

```bash
board_pattern=7x10
square_m=0.015
sp-vision-head --config "$head_config" capture --session "$check/head" --count 1 \
  --pattern "$board_pattern" --square-m "$square_m"
sp-vision-wrist --config "$wrist_config" capture --session "$check/wrist" --count 1 \
  --pattern "$board_pattern" --square-m "$square_m"
"${visual[@]}" --output "$check/pair" board-check \
  --head-view "$check/head/view-001" --wrist-view "$check/wrist/view-001" \
  --pattern "$board_pattern" --square-m "$square_m"
```

Wait for each pose to settle and press `s` in each preview. You can also point to two existing independent `view-*/` directories if the board and base remained fixed between captures. A WebSocket bridge that exposes head color, wrist color and named joint feedback can acquire the pair directly using `board-check --profile configs/robot_profile.json` with the same board arguments.

## 3. Verify corner identity and read the result

Open `pair/head-corners.png` and `pair/wrist-corners.png`. Confirm that **(0,0) is the same physical inner corner in both images**. The expected first status is `needs_corner_identity_review` with a nonzero exit code. If numbering is reversed, replay into a new directory with `--flip-head` or `--flip-wrist`, inspect the images, then confirm using the same flip options.

```bash
"${visual[@]}" --output "$check/report" board-check --capture "$check/pair" \
  --pattern "$board_pattern" --square-m "$square_m" --confirm-corner-order
```

Read `report/board-check.json`. Once corner identities are confirmed, the default relative board-pose limits for `passed: true` are **15 mm and 2°**. The stricter limit applies when the two configs differ. The report also includes the RMS and maximum pixel errors for the two directions of cross-projection. This evaluates camera-to-camera agreement. For physical probe error in the robot base frame, choose [independent touch validation](touch_validation.md).

## Optional live overlay

Use a WebSocket bridge that exposes head RGB and named joint feedback. Press Space in the desktop window to freeze, click a consistent visible lens feature, then press `s` to save. The click records the pixel displacement from the predicted optical center.

```bash
"${visual[@]}" --output "$check/overlay" live --profile configs/robot_profile.json
```

Use `mock` for a synthetic preview or `replay --capture PATH` to recompute a saved overlay frame offline. The original tool comes from the deployment repository. [Upstream source and guide](https://github.com/AcSg999/tron2_deployment_on_dc/blob/c0d700a/docs/wrist-in-head-projection.md)

## Three-camera check and export

Set `head_fit`, `left_fit` and `right_fit` to the three fitted sessions and `robot_accid` to the local robot identifier. Use a new directory for each output. The bundle copies six passing results, records their hashes and preserves any fitted shoulder-roll correction. Keep the bundle local because it contains the identifier and original files.

```bash
sp-vision-export-bundle \
  --head-config configs/head_config.json \
  --left-config configs/wrist_left_config.json \
  --right-config configs/wrist_config.json \
  --head-session "$head_fit" --left-session "$left_fit" --right-session "$right_fit" \
  --robot-accid "$robot_accid" --output-dir data/three-camera-bundle

sp-vision-recheck \
  --head-config configs/head_config.json \
  --left-config configs/wrist_left_config.json \
  --right-config configs/wrist_config.json \
  --bundle data/three-camera-bundle/calibration_bundle.json \
  --profile configs/robot_profile.json --pattern 7x10 --square-m 0.015 \
  --output data/tri-check
```

Use your measured checkerboard dimensions or replace the checkerboard flags with `--board lab-aruco`. Keep the same fixed board visible in all three cameras. Live capture matches compressed ROS 2 color images and joint states by header timestamp over a single SSH connection. For offline checks, replace `--profile PATH` with `--capture DIR` for a previous check or `--views HEAD LEFT RIGHT` for individual view directories. Only add `--assume-static-board` if the board stayed fixed relative to the base between separate views.

Read `tri-check.json` for per-camera PnP RMS, pairwise pose differences and cross-projection errors in both directions. Passing requires all three detections and all pairwise pose checks within their limits. This measures relative agreement. Use independent measurements to assess absolute accuracy.

### Preview both wrists in the head image

```bash
python -m sp_vision.preview_wrist_in_head --bundle data/three-camera-bundle/calibration_bundle.json \
  --head-config configs/head_config.json --left-config configs/wrist_left_config.json \
  --right-config configs/wrist_config.json
```

The preview reads head RGB and joints over ROS 2 SSH. Press Space to freeze or resume, click a lens to freeze and measure pixel displacement, or right-click to clear. Toggle the saved offset with `c`, zero offset with `0` and axes with `a`. Press `s` to save and `q` to exit. Both projections use the same calibrated camera mounts. Only the joint offset changes.
