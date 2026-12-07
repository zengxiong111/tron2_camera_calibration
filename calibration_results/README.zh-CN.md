# 已发布的 TRON2 相机标定结果

[English](README.md) · [标定指南](../README.zh-CN.md)

已发布参数覆盖头部和右腕。左腕参数可按标定指南用 `wrist_left_config.json` 生成。

## 文件与验收状态

| 相机与批次 | 参数文件 | 独立触点验证 |
|---|---|---|
| 头部 · 2026-11-12 | [内参](head/2026-11-12/head_intrinsics.json) · [外参](head/2026-11-12/head_extrinsics.json) · [报告](head/2026-11-12/calibration_summary.json) | 尚未执行 |
| 右腕 · 2026-11-12 | [内参](right_wrist/2026-11-12/wrist_intrinsics.json) · [外参](right_wrist/2026-11-12/wrist_extrinsics.json) · [报告](right_wrist/2026-11-12/calibration_summary.json) | 尚未执行 |
| 头部 · 2026-09-23 | [内参](head/2026-09-23/head_intrinsics.json) · [外参](head/2026-09-23/head_extrinsics.json) | 最大误差 14.42 mm，超过 10 mm 阈值 |
| 右腕 · 2026-10-05 | [内参](right_wrist/2026-10-05/wrist_intrinsics.json) · [外参](right_wrist/2026-10-05/wrist_extrinsics.json) | 最大误差 12.26 mm，超过 10 mm 阈值 |

四组参数均通过离线内外参拟合检查。11 月报告记录了拟合指标、来源路径和 SHA-256 校验值。[10 月发布清单](manifest.json)保留了两个历史批次的来源和触点结果。

## 使用参数

- `camera_matrix` 是像素内参矩阵，`distortion` 的顺序为 `[k1, k2, p1, p2, k3]`。使用与标定时一致的彩色流、裁剪和 640×480 尺寸。右腕参数对应缩放后的彩色流。
- `T_A_B` 把 B 坐标系的坐标转到 A。变换矩阵为 4×4，平移单位为米。光学坐标轴为 +x 向右、+y 向下、+z 向前。
- `T_pitch_camera` 把头部彩色光学坐标转换到 `head_pitch_Link`。`T_wrist_roll_camera` 把腕部相机坐标转换到同侧 roll 连杆（右腕 `wrist_roll_R_Link`、左腕 `wrist_roll_L_Link`）。已发布的右腕参数使用模型坐标系 `right_wrist_camera_color_optical_frame`，采集图像的 ROS 坐标系为 `right_color_optical_frame`。使用前核对现场 TF 名称。
- 计算基座下的相机位姿时，用图像同步的关节角求安装连杆位姿，再乘相机外参。9 月头部批次早于 D455 模型更新，验收前应基于实际模型重新求解和触碰验证。
- `T_base_board` 是本次会话的棋盘位姿。桌面任务要求物理基座原点高于桌面 0.45 m，11 月报告将该安装高度标为未测量。
