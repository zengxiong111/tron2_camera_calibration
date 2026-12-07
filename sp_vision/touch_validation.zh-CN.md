# 独立触点验证

[English](touch_validation.md) · [头部标定](head_calib.zh-CN.md) · [腕部标定](wrist_calib.zh-CN.md)

相机用图像预测三个角点的三维位置，操作者用刚性触针逐点接触。程序读取实测关节角和触针 TCP，计算触点位置，再与预测值比较。

先按对应相机指南完成内外参拟合，确认两项 `passed: true`。在同一个 Bash 终端继续，沿用 `calibrate`、`fit`、`intrinsics`、`extrinsics` 和 `touch_side`。确认 `capture.state_profile` 指向实机 profile，运行环境能导入 `tron2_env`。同一把触针的安装和手指姿态从 TCP 标定到触点验证都要保持固定。

## 1. 标定触针 TCP

```bash
check="$fit/touch-$(date +%Y%m%d-%H%M%S)"
tcp="$check/tcp.json"
```

用选定手臂的触针抵住同一个固定点，改变至少四种明显不同的腕部朝向。以下命令**逐条执行**，每次在新朝向接触固定点并停稳后，再执行对应的一条。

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

确认 `tcp.json` 中 `passed: true`。默认要求相对转角达到 15°、最大残差不超过 5 mm。姿态不足时补采绕不同轴的姿态。已有通过的 TCP 只有在同一触碰侧、腕部坐标系和触针安装一致时才可复用，此时把 `tcp` 指向该报告。

## 2. 单独拍照并选点

```bash
calibrate capture --session "$check/image" --count 1
```

棋盘完整入镜并停稳后，按 `s` 保存。查看 `view-001/corners.png`，确认角点顺序和拟合时一致。棋盘从拍照到最后一次触碰都应保持固定。

```bash
calibrate select-validation --frame "$check/image/view-001" \
  --intrinsics "$intrinsics" --extrinsics "$extrinsics" \
  --output "$check/selection.json"
```

在窗口选择三个分散且不共线的内角点，按 Enter 确认。也可用三个 `--corner 行,列` 指定角点，索引从 0 开始。查看生成的 `selection.png`，将标记 1、2、3 对应到实际棋盘。

## 3. 按顺序实际触碰

操作者使用现场已有的控制界面，低速让触针依次触碰 1、2、3，避免推动棋盘。每次触实并停稳后才执行对应的一条 `state`，保存的是当下控制器实测状态。

```bash
calibrate state --output "$check/touch-01.json"
calibrate state --output "$check/touch-02.json"
calibrate state --output "$check/touch-03.json"
```

## 4. 生成验证报告

```bash
calibrate validate --selection "$check/selection.json" \
  --side "$touch_side" --tcp "$tcp" \
  --states "$check/touch-01.json" "$check/touch-02.json" "$check/touch-03.json" \
  --output "$check/validation.json"
```

报告给出每点的 `error_m`、三点最大值 `max_error_m` 和阈值 `limit_m`。默认三点最大误差不超过 10 mm 时，`passed` 为 `true`。保留同步图、选点图和三份状态。误差偏大时先核对标号与触碰顺序、TCP 安装、棋盘是否移位以及相机与关节状态同步，再重做对应步骤。
