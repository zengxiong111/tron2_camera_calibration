# TRON2 相机标定

[English](README.md)

支持 TRON2 头部、左腕和右腕彩色相机的采集、内参标定和手眼外参求解。内外参通过后，可选择双相机视觉验证或独立触点验证。采集和状态命令只读取传感器数据。

## 安装

需要 Python 3.10+（含 `venv`）。Ubuntu 如缺少 OpenCV 共享库，先安装 `libgl1 libglib2.0-0`。

```bash
git clone https://github.com/zengxiong111/tron2_camera_calibration.git
cd tron2_camera_calibration
TRON2_PYTHON=python3 bash scripts/install.sh
source .venv/bin/activate
```

脚本创建 `.venv`、安装依赖并检查四个命令入口。已有环境会检查 Python 版本，不会重建。可用 `TRON2_PYTHON` 指定解释器、`TRON2_PIP_INDEX_URL` 指定软件源；脚本不安装 ROS 或 `tron2_env`。

## 操作指南

| 指南 | 内容 |
|---|---|
| [头部相机](sp_vision/head_calib.zh-CN.md) | 配置 ROS 1 或 WebSocket、采集头姿、求内外参 |
| [左腕和右腕相机](sp_vision/wrist_calib.zh-CN.md) | 选侧、检查图像和关节映射、采集与求解 |
| [双相机视觉验证](sp_vision/visual_validation.zh-CN.md) | 用头部和所选腕部的标定板图像量化相对误差，可选实时投影叠加 |
| [独立触点验证](sp_vision/touch_validation.zh-CN.md) | 标定触针 TCP、拍照选点、逐点实触、查看报告 |

## 准备配置

从仓库根目录进入 `sp_vision/`。只复制所需相机的配置，已有配置（含实测尺寸）可继续使用。

| 相机 | 示例 → 本地配置（均在 `configs/`） | 默认数据目录 |
|---|---|---|
| 头部 | `head_config.example.json` → `head_config.json` | `data/head_camera_session/` |
| 左腕 | `wrist_left_config.example.json` → `wrist_left_config.json` | `data/left_wrist_camera_session/` |
| 右腕 | `wrist_config.example.json` → `wrist_config.json` | `data/wrist_camera_session/` |

- 打印并固定平整的棋盘。数清内角点（例如 7×10），填入 `board.columns` 和 `board.rows`。沿横、纵方向各量多个方格的总长度，除以方格数，确认一致后换算成米，填入 `board.square_m`。采集、求解和验证使用同一实测尺寸。
- 头部使用本机 ROS 1 Noetic 或 WebSocket 桥接，只需彩色图像和同步头部关节状态。复制 `robot_profile.example.json` 为 `robot_profile.json`，填写 `camera` 连接项，让 `capture.profile` 指向它。
- 左右腕通过 SSH 公钥登录相机主机，读取 ROS 2 Foxy 的彩色图像和同步关节状态。检查 `capture.host`、ROS 环境和域编号，必要时设置 `capture.ssh_identity_file`。左、右腕分别使用 `/camera/left/color/image_resized/compressed` 和 `/camera/right/color/image_resized/compressed`。
- `state` 和腕部 `probe` 的可选控制器对比需要兼容的 `tron2_env`。在 `robot_profile.json` 中填入 `robot.host` 和 `robot.port`，再设置相机配置的 `capture.state_profile`。

配置内的相对路径以配置文件所在目录为准。命令中的数据路径以当前目录为准。

## 采集与求解

在 `sp_vision/` 下运行选定相机的命令。下面的腕部示例使用左腕，改用右腕时把配置换成 `configs/wrist_config.json`。

```bash
# 头部
sp-vision-head --config configs/head_config.json capture --count 40
sp-vision-head --config configs/head_config.json intrinsics
sp-vision-head --config configs/head_config.json extrinsics

# 左腕
wrist_config=configs/wrist_left_config.json
sp-vision-wrist --config "$wrist_config" probe
sp-vision-wrist --config "$wrist_config" capture --count 40
sp-vision-wrist --config "$wrist_config" intrinsics
sp-vision-wrist --config "$wrist_config" extrinsics
```

腕部 `probe` 可在无棋盘时检查彩色图像与关节状态是否同步。采集时保持棋盘固定，改变头部或所选腕部的姿态，停稳后按 `s` 保存。腕部至少绕两个不平行的轴改变朝向。`f` 翻转角点顺序，`r` 或空格重拍，`q` 退出。默认首次保存时会将原会话备份到同级目录，要追加请用 `--append`。

内参和外参都应显示 `passed: true`。左、右腕输出分别对应 `wrist_roll_L_Link`、`wrist_roll_R_Link`，且各自使用对应分辨率的内参。若指定 `--session`，采集、内参和外参命令使用同一目录，后续验证也显式引用该会话的结果。

## 使用实验室 ArUco 板

这块板使用 `DICT_6X6_50`，默认方向为 4 列 × 3 行，ID 从 36 到 47，从左向右逐行排列。如果板上看到 3 列 × 4 行、左上角是 ID 39，顺时针转 90° 就是默认方向。板坐标原点在 ID 36 黑框的左上角，X 向右，Y 向下。采集时可把板固定在其他朝向，检测器按标签 ID 和方向建立对应关系。

`--board lab-aruco` 使用这块板的实测尺寸，黑框外边长为 **38 mm**，相邻黑框净间距为 **8 mm**。如需覆盖尺寸，可传 `--marker-size-mm` 和 `--marker-gap-mm`，单位均为毫米。采集时保持板固定，让板覆盖图像不同区域，并改变拍摄角度。画面里至少要有 3 个完整标签，并通过覆盖率和边距检查。

激活 `.venv` 后在 `sp_vision/` 下运行。使用独立会话保存新数据。

```bash
board_args=(--board lab-aruco)

head_session=data/head_lab_aruco
python calibration.py --config configs/head_config.json capture --session "$head_session" "${board_args[@]}"
python calibration.py --config configs/head_config.json intrinsics --session "$head_session" --output "$head_session/head_intrinsics.json" "${board_args[@]}"
python calibration.py --config configs/head_config.json extrinsics --session "$head_session" --intrinsics "$head_session/head_intrinsics.json" --output "$head_session/head_extrinsics.json" "${board_args[@]}"

wrist_config=configs/wrist_left_config.json
wrist_session=data/left_wrist_lab_aruco
python calibration_wrist.py --config "$wrist_config" capture --session "$wrist_session" "${board_args[@]}"
python calibration_wrist.py --config "$wrist_config" intrinsics --session "$wrist_session" "${board_args[@]}"
python calibration_wrist.py --config "$wrist_config" extrinsics --session "$wrist_session" "${board_args[@]}"
```

用右腕时，改用 `configs/wrist_config.json` 并选择右腕会话目录。如果头部使用本地 ROS 2 SSH 采集脚本，头部采集命令可换成下方命令，之后使用同一会话求解。

```bash
python capture_head_ros2.py --config configs/head_config.json --session "$head_session" "${board_args[@]}"
```

双相机视觉验证的 `board-check` 也接受这组板参数。触点验证选点使用棋盘格。

## 选择一种验证方式

| 方式 | 需要 | 判定依据 |
|---|---|---|
| [双相机视觉验证](sp_vision/visual_validation.zh-CN.md) | 已标定的头部和任一侧腕部，以及两者拍到的同一固定棋盘 | 确认角点对应后，两个估计棋盘位姿之间的差异默认须 ≤15 mm、≤2°。无需触针。 |
| [独立触点验证](sp_vision/touch_validation.zh-CN.md) | 任一已标定相机、刚性触针和控制器关节反馈 | 相机预测点与实触点之间的最大三维距离默认须 ≤10 mm。 |

按任务要求选一条。双相机报告衡量相对一致性，触点报告衡量基座坐标系下的实体触点误差。单独标定一台相机时可选触点验证；具备两套内外参时可选视觉验证。两种方式各自保存验收报告。

## 准备资料

- [棋盘格生成器](https://calib.io/zh/pages/camera-calibration-pattern-generator)：生成和下载打印图案。
- [TRON2 SDK 开发指南](https://www.limxdynamics.com/zh/documents/847884267345285120)：开发连接说明及 SSH 登录密码。腕部脚本使用免密登录，请先按指南登录并授权公钥。
- [TRON2 用户手册](https://www.limxdynamics.com/zh/documents/844648486841487360)：联网步骤及 Wi-Fi 密码。
- [TRON2 官方机器人模型](https://github.com/limxdynamics/tron2-robot-description)：双臂＋头部等配置的 URDF/xacro 与模型资源；选择与实机一致的型号。仓库自带模型是求解器使用的运动学快照，不随官方仓库自动更新。

## 结果与坐标约定

[已发布结果](calibration_results/README.zh-CN.md)包含头部和右腕参数。2026-11-12 批次通过离线拟合，独立触点验证尚未执行。左腕可按上面的流程生成自己的参数。

`T_A_B` 表示从 B 到 A 的变换，平移单位为米、关节角为弧度。桌面任务中，物理基座原点固定高于桌面顶部 **0.45 m**，即 `z_physical_base_world - z_tabletop_world = 0.45 m`；不能用 URDF root 或腕部原点代替物理基座原点。模型快照不包含网格，只用于运动学求解。内外参 `passed: true` 不代表独立触碰验收通过。

本地配置、图像和新生成的报告放在忽略目录中（如 `data/`），不提交密码、私钥或采集数据。

## 开发与许可证

```bash
python -m pip install -e '.[test]'
python -m pytest -q
```

[MIT 许可证](LICENSE)，保留 Jerry Lo 的原始版权声明。感谢 [AcSg999](https://github.com/AcSg999)、[Shukashuki](https://github.com/Shukashuki)、[peasgo](https://github.com/peasgo) 和 [Wangbaiyue007](https://github.com/Wangbaiyue007)。

来源：标定工具与运动学快照引入自 [tron2_deployment_on_dc](https://github.com/AcSg999/tron2_deployment_on_dc) 的 `sp_vision/`（`dbd6c2f2d0718f38c86fac34dc86788ad43c60b5`）；桥接适配器源于 [dexpipe](https://github.com/Shukashuki/dexpipe) 的 `hardware/tron2_rgbd.py`（`1e4a810de477bda7f621db553ecd496bb0884f2f`）；只读控制器适配器参考 [tron2_env](https://github.com/limxdynamics/tron2_env)（`03e39d3f7d66dcb096b41f03612fdab2f8c10ea5`）。

## ROS 2 实时采集

在 `sp_vision` 目录中使用 `sp-vision-head --config configs/head_config.json capture --transport ros2-ssh`，或用 `sp-vision-wrist --config configs/wrist_config.json capture`。两条命令都可以加 `--auto` 或 `--append`。使用左腕时改成 `configs/wrist_left_config.json`。指定 `--preview-intrinsics` 可用已有的同尺寸内参辅助棋盘方向判定，后续求解仍根据实际保存数据进行。

默认手动保存。加 `--auto` 后，由操作者改变姿态，程序通过 SSH 只读订阅 ROS 2 数据。头部与腕部均可配置 `capture.host`、`capture.ros_setup`、`capture.ros_domain_id` 和 `capture.ssh_identity_file`。头部话题默认来自 profile。可按 pitch、yaw 顺序设置 `capture.head_joint_names`。配置项 `capture.preview_intrinsics` 相对配置文件解析，命令行参数优先。

自动采集等待关节静止至少 0.6 秒，最大变化为 0.25°。角点和时间同步达标，且相对上一帧的旋转、平移或棋盘像素中心变化达到 8°、4 cm 或 60 px 之一时，连续满足 0.5 秒会保存并响一声。`u` 或 Backspace 可撤销本次最近一次保存。每帧实时落盘。退出后可用 `--append` 补拍，并保留有明显姿态变化的最后 6 张作盲测。

要在自动采满后才替换编号视图，可设置 `capture.replace_on_complete` 为 `true`。中途退出时丢弃本轮暂存帧，原会话不变。采满后旧视图移入备份目录，其他文件保留，需重新求解标定结果。`--append` 始终直接追加。

腕部可用 `extrinsics --fit-joint-offset proximal_roll` 拟合肩滚补偿。三路都通过求解后，用 `sp-vision-export-bundle` 打包与 `sp-vision-recheck` 复验。见[三相机快检](sp_vision/visual_validation.zh-CN.md#三相机快检和打包)。
