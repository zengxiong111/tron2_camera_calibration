# TRON2 camera calibration

[简体中文](README.zh-CN.md)

Capture and calibrate the TRON2 head, left-wrist and right-wrist color cameras, then solve hand-eye extrinsics. Choose dual-camera visual validation or independent touch validation after fitting. Capture and state commands read sensor data.

## Install

Use Python 3.10+ with `venv`. On Ubuntu, install `libgl1 libglib2.0-0` if OpenCV shared libraries are missing.

```bash
git clone https://github.com/zengxiong111/tron2_camera_calibration.git
cd tron2_camera_calibration
TRON2_PYTHON=python3 bash scripts/install.sh
source .venv/bin/activate
```

The installer creates `.venv`, installs dependencies, and checks all six CLI entrypoints. It checks an existing environment without rebuilding it. Override `TRON2_PYTHON` for another interpreter or `TRON2_PIP_INDEX_URL` for another package index. ROS and `tron2_env` require separate installation.

## Operator guides

| Guide | Steps |
|---|---|
| [Head camera](sp_vision/head_calib.md) | Configure ROS 1, WebSocket or ROS 2 over SSH, capture head poses and fit parameters |
| [Left and right wrist cameras](sp_vision/wrist_calib.md) | Select a side, check image and joint mapping, then capture and fit |
| [Reuse wrist poses](sp_vision/replay_wrist.md) | Inspect saved poses and collect new images during an externally controlled replay |
| [Dual-camera visual validation](sp_vision/visual_validation.md) | Measure relative board-pose error, with an optional live projection overlay |
| [Independent touch validation](sp_vision/touch_validation.md) | Calibrate the probe TCP, select corners, touch them in order and read the report |

## Configure

From the repository root, enter `sp_vision/`. Copy the example for the camera you need if it has no local config yet.

| Camera | Example → local config (in `configs/`) | Default data directory |
|---|---|---|
| Head | `head_config.example.json` → `head_config.json` | `data/head_camera_session/` |
| Left wrist | `wrist_left_config.example.json` → `wrist_left_config.json` | `data/left_wrist_camera_session/` |
| Right wrist | `wrist_config.example.json` → `wrist_config.json` | `data/wrist_camera_session/` |

- Print and mount a flat checkerboard. Set `board.columns` and `board.rows` to the inner-corner counts (for example, 7×10). Measure several consecutive squares on each axis and divide by their count. Check that both axes agree, then set `board.square_m` to the measured side length in metres. Use the same dimensions for capture, fitting and validation.
- Head capture uses local ROS 1 Noetic or a WebSocket bridge and reads only color and synchronized head joint state. Copy `robot_profile.example.json` to `robot_profile.json`, enter the `camera` connection settings, and point `capture.profile` to it.
- Both wrists use SSH public-key login to read color and synchronized joint state from ROS 2 Foxy on the camera host. Check `capture.host`, the ROS environment and domain, and set `capture.ssh_identity_file` if needed. The left and right color topics are `/camera/left/color/image_resized/compressed` and `/camera/right/color/image_resized/compressed`, respectively.
- `state` and the optional controller comparison in wrist `probe` need a compatible `tron2_env`. Set `robot.host` and `robot.port` in `robot_profile.json`, then point the camera's `capture.state_profile` to it.

Paths inside a config are relative to its location. Data paths in commands are relative to your working directory.

## Capture and solve

Run the commands for your camera from `sp_vision/`. The wrist example uses the left camera. For the right camera, set the config to `configs/wrist_config.json`.

```bash
# Head
sp-vision-head --config configs/head_config.json capture --count 40
sp-vision-head --config configs/head_config.json intrinsics
sp-vision-head --config configs/head_config.json extrinsics

# Left wrist
wrist_config=configs/wrist_left_config.json
sp-vision-wrist --config "$wrist_config" probe
sp-vision-wrist --config "$wrist_config" capture --count 40
sp-vision-wrist --config "$wrist_config" intrinsics
sp-vision-wrist --config "$wrist_config" extrinsics
```

Wrist `probe` checks image and joint-state synchronization without a checkerboard. Keep the board fixed during capture, vary the head or selected wrist pose, and press `s` after each pose settles. Vary wrist orientation around at least two nonparallel axes. Press `f` to reverse corner order, `r` or Space to reacquire, or `q` to quit. Press `u` to undo the last save from this run. The first successful save moves a previous session to a sibling backup directory. Use `--append` to add views.

Check that both fits report `passed: true`. Left and right wrist results use `wrist_roll_L_Link` and `wrist_roll_R_Link` respectively, with intrinsics matched to the camera's image resolution. If you set `--session`, use the same directory for capture, intrinsics and extrinsics, then pass that session's result paths to the validation commands.

## Live ROS 2 capture

For a continuous preview, add `--transport ros2-ssh` to head capture. Wrist capture already uses SSH. Add `--auto` to either command to save distinct poses after settling. An optional `--preview-intrinsics PATH` helps resolve checkerboard orientation and must match the image size.

Automatic capture requires at least 0.6 s of joint feedback within 0.25°. It checks synchronization, board quality and change from the last save (8° rotation, 4 cm translation or 60 px board-center shift). A qualifying pose held for 0.5 s triggers a save. Each view is written immediately. Keep the final six views diverse for the default holdout.

Wrist `extrinsics --fit-joint-offset proximal_roll` estimates a shoulder-roll offset from training views. After all three fits pass, [export a bundle and check the cameras together](sp_vision/visual_validation.md#three-camera-check-and-export).

## ArUco grid

The `--board lab-aruco` preset uses `DICT_6X6_50` IDs 36–47 in row-major order on a 4×3 grid. The top-left corner of ID 36 is the origin, with X to the right and Y down. Each black square is 38 mm across with an 8 mm gap. Set `--marker-size-mm` and `--marker-gap-mm` to match your print. At least three complete markers must pass the coverage and border checks.

Use the same board options for capture, intrinsics, extrinsics and visual checks. Start a fresh session per camera. For example, from `sp_vision/` in Bash, run the following commands.


```bash
board_args=(--board lab-aruco)
head_fit=data/head_lab_aruco
head=(sp-vision-head --config configs/head_config.json)
"${head[@]}" capture --session "$head_fit" "${board_args[@]}"
"${head[@]}" intrinsics --session "$head_fit" --output "$head_fit/head_intrinsics.json" "${board_args[@]}"
"${head[@]}" extrinsics --session "$head_fit" --intrinsics "$head_fit/head_intrinsics.json" --output "$head_fit/head_extrinsics.json" "${board_args[@]}"

left_fit=data/left_wrist_lab_aruco
wrist=(sp-vision-wrist --config configs/wrist_left_config.json)
"${wrist[@]}" capture --session "$left_fit" "${board_args[@]}"
"${wrist[@]}" intrinsics --session "$left_fit" "${board_args[@]}"
"${wrist[@]}" extrinsics --session "$left_fit" "${board_args[@]}"
```

For the right wrist, use `configs/wrist_config.json` and a separate session. Touch selection still requires a checkerboard.

## Choose a validation method

| Method | Requires | Pass criteria |
|---|---|---|
| [Dual-camera visual validation](sp_vision/visual_validation.md) | A calibrated head and either calibrated wrist, viewing the same fixed board | After corner confirmation, the two board-pose estimates must agree within 15 mm and 2° by default. No probe is required. |
| [Independent touch validation](sp_vision/touch_validation.md) | Any one calibrated camera, a rigid probe and measured controller joints | The maximum distance between predicted and touched points must be at most 10 mm by default. |

Choose based on the task. The dual-camera report measures relative agreement. The touch report measures physical point error in the base frame. Touch validation works with one calibrated camera. Visual validation uses a calibrated camera pair. Both methods save their own reports.

## Preparation references

- Generate and download a printable board. [Calibration pattern generator](https://calib.io/zh/pages/camera-calibration-pattern-generator)
- [TRON2 SDK development guide](https://www.limxdynamics.com/zh/documents/847884267345285120): development connections and SSH login password. Authorize your public key before using the wrist script's non-interactive login.
- [TRON2 user manual](https://www.limxdynamics.com/zh/documents/844648486841487360): network setup and Wi-Fi password.
- [Official TRON2 robot description](https://github.com/limxdynamics/tron2-robot-description): URDF/xacro and model resources including dual-arm/head variants. Select the actual hardware variant. Bundled solver snapshots do not automatically track upstream changes.

## Results and frames

The [published results](calibration_results/README.md) cover the head and right wrist. The 2026-11-12 batch passed offline fitting and is awaiting independent touch validation. Use the workflow above to produce results for your left wrist.

`T_A_B` maps B into A; translations use metres and joint angles use radians. For tabletop work, the physical-base origin is fixed **0.45 m above the tabletop**: `z_physical_base_world - z_tabletop_world = 0.45 m`. Resolve the physical-base frame rather than substituting the URDF root or wrist origin. Bundled models contain kinematics without meshes. An intrinsic/extrinsic `passed: true` does not establish independent touch acceptance.

Keep local configuration, images and generated reports in ignored locations such as `data/`. Do not commit passwords, private keys or capture datasets.

## Development and license

```bash
python -m pip install -e '.[test]'
python -m pytest -q
```

[MIT license](LICENSE), retaining Jerry Lo’s original copyright notice. Thanks to [AcSg999](https://github.com/AcSg999), [Shukashuki](https://github.com/Shukashuki), [peasgo](https://github.com/peasgo), and [Wangbaiyue007](https://github.com/Wangbaiyue007).

Sources: tools and kinematic snapshots from [tron2_deployment_on_dc](https://github.com/AcSg999/tron2_deployment_on_dc), `sp_vision/` at `dbd6c2f2d0718f38c86fac34dc86788ad43c60b5`; bridge adapter derived from [dexpipe](https://github.com/Shukashuki/dexpipe), `hardware/tron2_rgbd.py` at `1e4a810de477bda7f621db553ecd496bb0884f2f`; read-only controller adapter references [tron2_env](https://github.com/limxdynamics/tron2_env) at `03e39d3f7d66dcb096b41f03612fdab2f8c10ea5`.
