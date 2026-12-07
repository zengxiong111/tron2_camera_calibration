# Published TRON2 camera calibration results

[简体中文](README.zh-CN.md) · [Calibration guide](../README.md)

Published parameters cover the head and right wrist. To generate left-wrist parameters, follow the calibration guide with `wrist_left_config.json`.

## Files and validation

| Camera and batch | Parameters | Independent touch validation |
|---|---|---|
| Head, 2026-11-12 | [Intrinsics](head/2026-11-12/head_intrinsics.json) · [Extrinsics](head/2026-11-12/head_extrinsics.json) · [Report](head/2026-11-12/calibration_summary.json) | Pending |
| Right wrist, 2026-11-12 | [Intrinsics](right_wrist/2026-11-12/wrist_intrinsics.json) · [Extrinsics](right_wrist/2026-11-12/wrist_extrinsics.json) · [Report](right_wrist/2026-11-12/calibration_summary.json) | Pending |
| Head, 2026-09-23 | [Intrinsics](head/2026-09-23/head_intrinsics.json) · [Extrinsics](head/2026-09-23/head_extrinsics.json) | 14.42 mm maximum error, above the 10 mm limit |
| Right wrist, 2026-10-05 | [Intrinsics](right_wrist/2026-10-05/wrist_intrinsics.json) · [Extrinsics](right_wrist/2026-10-05/wrist_extrinsics.json) | 12.26 mm maximum error, above the 10 mm limit |

All four batches passed their offline intrinsic and extrinsic fitting checks. The November reports include fit metrics, source paths and SHA-256 hashes. The [October publication manifest](manifest.json) records the equivalent provenance and touch checks for the two earlier batches.

## Using the parameters

- `camera_matrix` is the pixel intrinsic matrix. `distortion` stores `[k1, k2, p1, p2, k3]`. Match the color stream, crop and 640×480 image size used during calibration. The right-wrist files use the resized color stream.
- `T_A_B` maps coordinates from B to A. The 4×4 matrices use metres for translation. Optical axes are +x right, +y down and +z forward.
- `T_pitch_camera` maps the head color optical frame into `head_pitch_Link`. `T_wrist_roll_camera` maps the selected wrist camera into its own roll link, `wrist_roll_R_Link` on the right and `wrist_roll_L_Link` on the left. The published right-wrist results use the model frame `right_wrist_camera_color_optical_frame`; the capture stream reports `right_color_optical_frame`. Check the deployed TF names before use.
- To express the camera pose in the base frame, compose the mount pose at the image timestamp with the camera extrinsic. Use the matching kinematic model. The September head batch predates the D455 model update. For the intended model, rerun the solve and independent touch validation before acceptance.
- `T_base_board` is the board pose for that session. For tabletop work, the physical-base origin must be 0.45 m above the tabletop. The November reports mark that mounting height as unmeasured.
