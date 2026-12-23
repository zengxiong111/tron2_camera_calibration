# 头部相机标定

[English](head_calib.md) · [安装与总览](../README.zh-CN.md) · [腕部指南](wrist_calib.zh-CN.md)

## 1. 准备棋盘和连接

安装后，从仓库根目录执行以下命令。后续步骤在同一个 Bash 终端中运行。

```bash
source .venv/bin/activate
cd sp_vision
test -e configs/head_config.json || cp configs/head_config.example.json configs/head_config.json
test -e configs/robot_profile.json || cp configs/robot_profile.example.json configs/robot_profile.json
```

将平整的印刷棋盘固定在相机能完整看到、触针能触及的位置。数清横向和纵向的内角点，写入 `head_config.json` 的 `board.columns` 和 `board.rows`。沿两个方向各量多个连续方格，取单格边长并换算为米，填入 `board.square_m`。例如，7×10 个内角点对应 8×11 个方格。棋盘有翘曲或横纵缩放不一致时，重新制作后再采集。

在 `head_config.json` 中将 `capture.profile` 和 `capture.state_profile` 指向 `robot_profile.json`。配置内相对路径以 JSON 所在目录为准。保持 `robot.urdf` 和 `robot.model_xml` 与实机运动学模型一致。

编辑 `robot_profile.json` 中的 `camera`，填写彩色话题 `color_topic` 和关节状态话题 `joint_state_topic`，再选择连接方式。

| `camera.backend` | 填写项 |
|---|---|
| `bridge` | 填写 `bridge_host`（含端口）和 `bridge_path`。若桥要求令牌，用 `token_env` 指定环境变量名，在终端设置该变量。 |
| `ros` | 本机需有 ROS 1 Noetic，且当前 Python 能导入 `rospy`、`message_filters` 和 `sensor_msgs`。填入 `ros_master_uri` 和本机可达的 `ros_ip`。 |

使用 ROS 2 SSH 时，先配置相机主机公钥登录。在头部配置中填写 `capture.host`、`capture.ros_setup` 和 `capture.ros_domain_id`，按需设置 `capture.ssh_identity_file`。该模式读取配置的话题，无需启动桥接。若关节名不同，按 pitch、yaw 顺序设置 `capture.head_joint_names`。

采集仅依赖彩色图和同步的头部关节角。独立触点验证的 `state` 另需可用的 `tron2_env`，并读取 profile 中实机的 `robot.host` 和 `robot.port`。

## 2. 采集约 40 个不同头姿

```bash
calibrate() { sp-vision-head --config configs/head_config.json "$@"; }
fit="data/head-$(date +%Y%m%d-%H%M%S)"
intrinsics="$fit/head_intrinsics.json"
extrinsics="$fit/head_extrinsics.json"
touch_side=right

calibrate capture --session "$fit" --count 40
```

如需 ROS 2 连续预览和自动保存，将上方采集命令换成 `calibrate capture --transport ros2-ssh --auto --session "$fit" --count 40`。

棋盘保持固定。通过现场已有控制界面改变头部姿态，让 yaw 和 pitch 都有足够跨度，并组合不同倾角与画面位置。每次停稳，确保整张棋盘在画面内、角点清晰。默认两轴各需至少 0.20 rad 的变化范围。ROS 2 SSH 预览使用一条连接持续接收图像和同步关节角。不带 `--auto` 时用 `s` 手动保存。

| 按键 | 操作 |
|---|---|
| `s` | 保存通过检查的帧 |
| `f` | 手动覆写自动判定的 180° 角点顺序 |
| `r` 或空格 | 恢复实时预览、重新采样 |
| `u` 或 Backspace | 撤销本次刚保存的一帧 |
| `q` 或 Esc | 退出 |

每帧保存 `color.png`、`corners.png` 和 `frame.json`，从 `view-001/` 开始。头部时间戳与图像的偏差须满足配置中两个同步阈值中较严格的一个，默认 100 ms。默认最后 6 个视角留作检查，采集时也要让这些视角有明显差异。每张图像和反馈作为完整的一帧落盘，提前退出也会保留已保存帧。在同一固定棋盘下补采时加 `--append`，补采后重新求解。非 `--append` 有旧会话时，首次成功保存会把旧会话移到旁边的备份目录。

## 3. 求解并检查结果

```bash
calibrate intrinsics --session "$fit" --output "$intrinsics"
calibrate extrinsics --session "$fit" --intrinsics "$intrinsics" --output "$extrinsics"
```

先确认内参 `passed: true`，查看 `rms_px`、`rejected_views` 和 `radial_monotonicity.minimum_radial_derivative`，后者应为正。再检查外参 `passed`、`training`、`holdout`、`outliers` 和 `model_consistency`。留出视角的残差能帮助发现拟合在新姿态下是否稳定。

外参 `T_pitch_camera` 将彩色光学坐标转换到 `head_pitch_Link`。在基座下使用它时，应由与图像同步的头部关节角计算 `T_base_pitch`，再与 `T_pitch_camera` 相乘。

## 4. 选择一种验证方式

- 已有同一台机器的腕部内外参，可按[双相机视觉验证](visual_validation.zh-CN.md)检查头部与腕部的相对几何。
- 需要验证实体触点误差时，保持同一终端和棋盘位置，按[独立触点验证](touch_validation.zh-CN.md)继续。本例为 `touch_side=right`，也可在记录 TCP 前选左臂。

## 常见失败

| 现象 | 先检查 |
|---|---|
| 相机无图或一直等同步 | 核对后端、地址、话题及头部关节消息；桥接走了代理时，将实机桥地址加入 `no_proxy`。 |
| 角点被拒或顺序跳到对角 | 核对内角点数、反光、模糊和遮挡，必要时按 `f` 后再保存。 |
| `insufficient head excitation` | 补采 yaw 和 pitch 都有明显变化的组合姿态。 |
| URDF/MJCF 一致性失败 | 核对机型、头部关节轴和相机安装链，使用与实机匹配的模型。 |
