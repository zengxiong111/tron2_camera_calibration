# Independent touch validation

[简体中文](touch_validation.zh-CN.md) · [Head calibration](head_calib.md) · [Wrist calibration](wrist_calib.md)

The camera predicts three corner positions from an image. The operator touches each corner with a rigid probe. The software uses measured joint angles and the probe TCP to compute the touch positions and compare them with the predictions.

First complete the selected camera guide and confirm that both fits pass. In the same Bash terminal, keep the `calibrate` function and the `fit`, `intrinsics`, `extrinsics` and `touch_side` variables. Verify that `capture.state_profile` points to the actual controller profile and that `tron2_env` is available. Keep the same probe mounting and finger posture throughout TCP calibration and validation.

## 1. Calibrate the probe TCP

```bash
check="$fit/touch-$(date +%Y%m%d-%H%M%S)"
tcp="$check/tcp.json"
```

Touch the same fixed point with the selected arm's probe in at least four distinct wrist orientations. **Run one line at a time**, after making contact and letting the arm settle in the corresponding pose.

```bash
calibrate state --output "$check/tcp/pose-01.json"
calibrate state --output "$check/tcp/pose-02.json"
calibrate state --output "$check/tcp/pose-03.json"
calibrate state --output "$check/tcp/pose-04.json"
```

```bash
calibrate pivot --side "$touch_side" \
  --states "$check/tcp/pose-01.json" "$check/tcp/pose-02.json" \
           "$check/tcp/pose-03.json" "$check/tcp/pose-04.json" \
  --output "$tcp"
```

Check for `passed: true` in `tcp.json`. The defaults require at least 15° of relative wrist rotation and a maximum residual of 5 mm. If the poses lack variation, add rotations about different axes. To reuse a passing TCP for the same arm, wrist frame and probe mounting, set `tcp` to that report's path.

## 2. Capture a separate validation image and select corners

```bash
calibrate capture --session "$check/image" --count 1
```

With the full board in frame and the pose settled, press `s`. Check `view-001/corners.png` for the same corner order used during fitting. Keep the board fixed from the image through the final touch.

```bash
calibrate select-validation --frame "$check/image/view-001" \
  --intrinsics "$intrinsics" --extrinsics "$extrinsics" \
  --output "$check/selection.json"
```

Pick three well-separated, noncollinear inner corners in the window and press Enter. You can also specify three zero-based `--corner ROW,COLUMN` arguments. Open `selection.png` and match labels 1, 2 and 3 to the physical board.

## 3. Touch the three physical corners

Use the existing robot controls to touch corners 1, 2 and 3 slowly with the probe. Keep the board in place. Once each touch is stable, run the corresponding `state` command to save the controller's measured joint state.

```bash
calibrate state --output "$check/touch-01.json"
calibrate state --output "$check/touch-02.json"
calibrate state --output "$check/touch-03.json"
```

## 4. Generate the validation report

```bash
calibrate validate --selection "$check/selection.json" \
  --side "$touch_side" --tcp "$tcp" \
  --states "$check/touch-01.json" "$check/touch-02.json" "$check/touch-03.json" \
  --output "$check/validation.json"
```

The report records each point's `error_m`, the maximum `max_error_m` and the limit `limit_m`. With the default limit, `passed` is true when the maximum of the three errors is at most 10 mm. Keep the synchronized image, marked selection and three state files. If the error is large, check the labels and touch order, probe mounting, board position and joint/image synchronization before repeating the affected step.
