# 双相机视觉验证

[English](visual_validation.md) · [头部标定](head_calib.zh-CN.md) · [腕部标定](wrist_calib.zh-CN.md) · [独立触点验证](touch_validation.zh-CN.md)

`sp-vision-visual` 用于检查头部和所选腕部相机的**相对几何一致性**。用 `board-check` 出具验证报告。可先用 `live` 把腕部相机的预测光学中心和三轴叠到头部 RGB 上，排查偏移。本工具只读取图像和实测关节。

## 1. 选定两组标定结果

在安装后的 `sp_vision/` 目录打开 Bash。把下面的会话路径换成本机已通过的标定结果，按需把 `wrist_side` 改为 `right`。已有环境可在仓库根目录重跑 `bash scripts/install.sh` 安装新入口。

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

使用同一台机器、同一基座坐标约定和对应的图像尺寸。每次运行指定一个新输出目录，保留原始报告和照片。

## 2. 采集同一固定棋盘

将棋盘固定在两台相机都能完整看到的位置。采集期间保持棋盘和机器人基座固定，各相机用与各自图像同步的关节状态。下例的尺寸仅为示范，换成实测值。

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

每个预览停稳后按 `s`。也可直接引用两份已有的独立 `view-*/`，前提是两次拍摄之间固定棋盘和基座未移动。若现有 WebSocket Bridge 能读到头部彩色、腕部彩色和具名关节状态，可用 `board-check --profile configs/robot_profile.json` 直接配对，保留相同的棋盘参数。

## 3. 核对角点和验收

打开 `pair/head-corners.png` 和 `pair/wrist-corners.png`，确认 **(0,0) 在两图中是同一个实体内角点**。首次检查正常状态是 `needs_corner_identity_review`，命令退出码非零，尚未通过。若编号翻转，用 `--flip-head` 或 `--flip-wrist` 回放到新目录，复核标注图后再确认。确认时沿用正确的翻转参数。

```bash
"${visual[@]}" --output "$check/report" board-check --capture "$check/pair" \
  --pattern "$board_pattern" --square-m "$square_m" --confirm-corner-order
```

读取 `report/board-check.json`。角点身份确认后，默认相对棋盘位姿差不超过 **15 mm 和 2°** 才会得到 `passed: true`。两套配置阈值不同时采用较严格者。报告还给出头部与腕部各自的双向重投影 RMS 和最大像素误差，供排查。该方法评估两台相机之间的一致性；需要评估机器人基座下的实体触点误差时，选用[独立触点验证](touch_validation.zh-CN.md)。

## 可选：实时叠加诊断

需要能输出头部彩色和具名关节反馈的 WebSocket Bridge。桌面窗口里用空格冻结，点选镜头上同一可见特征，按 `s` 保存证据。点击得到的距离是该特征与预测光学中心的像素偏差。

```bash
"${visual[@]}" --output "$check/overlay" live --profile configs/robot_profile.json
```

`mock` 可生成合成预览，`replay --capture 路径` 可复算已保存的叠加帧，两者均可离线运行。原始工具由部署仓库提供。[上游源码与说明](https://github.com/AcSg999/tron2_deployment_on_dc/blob/c0d700a/docs/wrist-in-head-projection.zh-CN.md)
