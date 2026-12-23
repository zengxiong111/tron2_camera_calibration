# Reuse wrist calibration poses

[简体中文](replay_wrist.zh-CN.md) · [Wrist calibration](wrist_calib.md)

Run these commands from `sp_vision/` with the installed environment active. The default config and session select the left wrist. For the right wrist, specify `--config configs/wrist_config.json --source data/wrist_camera_session`.

## Inspect a session offline

```bash
python -m sp_vision.replay_wrist inspect
python -m sp_vision.replay_wrist inspect --export data/left_wrist_poses.json
```

Each accepted view supplies seven measured joint angles in radians for the selected arm. Inspect the maximum change since the preceding view and check the URDF limit warnings. Select a subset with `--views 1-10,12,14-20` or omit out-of-range poses with `--in-limits-only`. The snapshots do not describe a continuous trajectory.

## Capture during an external replay

```bash
python -m sp_vision.replay_wrist watch --source data/left_wrist_camera_session --output data/left_wrist_repeat
```

Start the watcher before replaying an existing taught trajectory from the robot console. The watcher only subscribes to images and joint feedback. Stopping it leaves the external controller running. Keep the board fixed relative to the base. Allow a few seconds at each target.

By default, each joint must be within 1° of its target, with at most 0.25° variation over at least 0.6 s. Images must pass the usual detection and synchronization checks. Automatic checkerboard ordering requires one even and one odd inner-corner count, such as 7×10. For the ArUco preset use `--board lab-aruco`.

The watcher saves a new image, annotated image and measured state per pose. Use `--timeout 180` to allow 180 seconds per target. Use `--resume` with the same settings to continue an interrupted session. Run the wrist intrinsics and extrinsics commands on the new session.
