# 腕部相机标定

[English](wrist_calib.md) · [安装与总览](../README.zh-CN.md) · [头部指南](head_calib.zh-CN.md)

## 1. 选侧并准备连接

安装后，从仓库根目录执行以下命令。将第一处 `wrist_side=left` 按需改为 `right`。后续步骤在同一个 Bash 终端中运行。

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

用平整的印刷棋盘，数内角点并实测方格边长（米），填入相机配置的 `board.columns`、`board.rows` 和 `board.square_m`。两侧用独立配置和数据目录。

| 字段 | 左腕 | 右腕 |
|---|---|---|
| `robot.mount_link` | `wrist_roll_L_Link` | `wrist_roll_R_Link` |
| `robot.camera_frame` | `left_wrist_camera_color_optical_frame` | `right_wrist_camera_color_optical_frame` |
| `capture.color_topic` | `/camera/left/color/image_resized/compressed` | `/camera/right/color/image_resized/compressed` |
| ROS 图像 `frame_id` | `left_color_optical_frame` | `right_color_optical_frame` |

在相机配置中填写 `capture.host`（SSH 用户及主机）、`capture.ros_setup`、`capture.ros_domain_id` 和 `capture.joint_topic`。相机主机需要 ROS 2 Foxy 和可用的 SSH 公钥登录。如果需指定密钥，设置 `capture.ssh_identity_file`，例如 `~/.ssh/id_ed25519`。配置内相对路径以 JSON 所在目录为准。

要用控制器核对关节映射并做触点验证，在 `robot_profile.json` 中填写实机 `robot.host` 和 `robot.port`，将腕部配置的 `capture.state_profile` 指向它，并在运行环境提供兼容的 `tron2_env`。

## 2. 用 probe 核查图像与关节映射

让双臂停稳，使用所选腕部配置运行。画面里可以没有棋盘。

```bash
calibrate() { sp-vision-wrist --config "configs/$config_name.json" "$@"; }
fit="data/$wrist_side-wrist-$(date +%Y%m%d-%H%M%S)"
intrinsics="$fit/wrist_intrinsics.json"
extrinsics="$fit/wrist_extrinsics.json"
touch_side="$wrist_side"

calibrate probe --output "$fit/state-probe.json"
```

- 打开 `state-probe.png` 确认来自所选腕部。核对 JSON 的 `camera_frame_id`、`state_skew_ms`（默认门限 100 ms）和 14 个已映射关节角。
- `mapping_check.available: true` 时，`passed: true` 表示采集前后控制器关节变化、以及 ROS 2 与控制器差异都在 0.005 rad 以内。`available: false` 表示缺少控制器对比结果，应检查 `tron2_env` 和状态 profile。
- ROS 2 采集按名称记录双臂状态，外参计算使用所选侧的七个关节。映射不通过时先检查关节名称、顺序和采集期间是否静止。

## 3. 采集并求解

保持完整棋盘固定，通过现场已有控制界面改变所选手臂的姿态。让棋盘覆盖画面不同区域，并改变距离和倾角。腕部至少绕两个不平行的轴改变朝向，默认需要至少 20° 的姿态跨度。采集期间保持图像分辨率和缩放一致。

```bash
calibrate capture --auto --session "$fit" --count 40
calibrate intrinsics --session "$fit" --output "$intrinsics"
calibrate extrinsics --session "$fit" --intrinsics "$intrinsics" --output "$extrinsics"
```

`--auto` 在静止、角点和姿态变化达标后自动保存。也可按 `s` 保存，按 `f` 覆写自动角点顺序，按 `r` 或空格重拍，按 `u` 或 Backspace 撤销，按 `q` 或 Esc 退出。已保存帧会保留。保持棋盘固定，在同一会话补拍时用 `--append`。非 `--append` 的首次成功保存会把旧会话保存在旁边的备份目录。

如需估计该侧的肩滚运动学补偿，在 `extrinsics` 命令后加 `--fit-joint-offset proximal_roll`。补偿只用训练视角求解，保存的 `joint_compensation` 在 FK 中对实测角加一次。全部独立留出视角仍须通过。

确认两份结果都显示 `passed: true`。内参查看 `rms_px` 和径向畸变的最小导数。外参查看 `training`、`holdout`、`outliers` 和 `calibrated_from_nominal`。结果种类为 `sp_vision_left_wrist_extrinsics` 或 `sp_vision_right_wrist_extrinsics`，`T_wrist_roll_camera` 将该相机坐标转换到同侧 roll 连杆。用于基座坐标时，与图像同步的该侧连杆位姿相乘。

## 4. 选择一种验证方式

- 已有同一台机器的头部内外参，可按[双相机视觉验证](visual_validation.zh-CN.md)检查本侧腕部与头部的相对几何。
- 需要验证实体触点误差时，保持同一终端，按[独立触点验证](touch_validation.zh-CN.md)继续。示例使用同侧手臂及本次会话内外参。

## 常见失败

| 现象 | 先检查 |
|---|---|
| SSH 登录失败或尝试了过多密钥 | 确认相机主机已授权公钥。需要固定使用某一把密钥时填写 `capture.ssh_identity_file`。 |
| `probe` 取不到同步图像 | 核对选侧、彩色话题、图像坐标系、ROS 环境和域编号，以及关节时间戳。 |
| 腕部姿态跨度不足或几乎只绕一根轴 | 补采围绕不同轴的倾斜姿态，让留出帧也有足够变化。 |
| 内外参和图像不匹配 | 核对相机侧别、配置、彩色话题、分辨率以及结果所属会话。 |
