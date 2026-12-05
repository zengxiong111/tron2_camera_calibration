# 腕部相机标定（左/右）

[English](wrist_calib.md)

按 [README](../README.zh-CN.md) 跑一次 `scripts/install.sh` 后（正是该步骤生成 `.venv/bin/python`），先在仓库根目录执行 `source .venv/bin/activate`，再执行 `cd sp_vision` 运行以下脚本示例；下文命令中的 `python` 即该环境解释器。配置中的相对路径以 JSON 所在目录为基准，数据及结果路径以当前工作目录为基准。命令只读取传感器或执行离线求解，不驱动机器人。

这是适用于左腕或右腕彩色相机的独立只读流程。从本目录运行命令。右腕示例使用 `configs/wrist_config.json` 和 `data/wrist_camera_session/`；左臂和左腕相机请使用下面的左腕快速开始。采集数据不会进入 Git。模型文件随本目录提供，离线标定不再依赖外部仓库。程序不驱动机器人。

## 左腕快速开始

从仓库根目录进入 `sp_vision/`。仅在缺少左腕本地配置时创建；已有本地配置中的主机、SSH 密钥和实测棋盘尺寸会保留：

```bash
cd sp_vision
cp -n configs/wrist_left_config.example.json configs/wrist_left_config.json
```

检查该文件中的 `capture.host`、`capture.ssh_identity_file`、ROS 环境/域编号及棋盘尺寸。左腕示例为 **7×10 个内角点、方格边长 0.015 m**；请实测实体棋盘，必要时修改 `board.square_m`。下方右腕示例提到的 0.021 m 是另一个示例，不是强制尺寸。桌面作业须遵守[固定 0.45 m 桌面/基座约束](../TABLETOP_FRAME_CONTRACT.zh-CN.md)。

| 设置 | 左腕 | 右腕 |
| --- | --- | --- |
| 本地配置 | `configs/wrist_left_config.json` | `configs/wrist_config.json` |
| `robot.mount_link` | `wrist_roll_L_Link` | `wrist_roll_R_Link` |
| `robot.camera_frame` | `left_wrist_camera_color_optical_frame` | `right_wrist_camera_color_optical_frame` |
| `capture.color_topic` | `/camera/left/color/image_resized/compressed` | `/camera/right/color/image_resized/compressed` |
| ROS 图像 `frame_id` | `left_color_optical_frame` | `right_color_optical_frame` |

以下命令在同一个终端执行。新建会话目录可保留旧数据。`probe` 不要求棋盘，会保存图像及同步的带名称关节状态；其中可选的控制器交叉比较需要 `tron2_env`。`mapping_check` 不可用时，不能认定 ROS 与控制器的关节映射已通过。

```bash
WRIST_SESSION="data/left-wrist-$(date +%Y%m%d-%H%M%S)"

../.venv/bin/python calibration_wrist.py --config configs/wrist_left_config.json \
  probe --output "$WRIST_SESSION/state-probe.json"

../.venv/bin/python calibration_wrist.py --config configs/wrist_left_config.json \
  capture --session "$WRIST_SESSION" --count 40

../.venv/bin/python calibration_wrist.py --config configs/wrist_left_config.json \
  intrinsics --session "$WRIST_SESSION" \
  --output "$WRIST_SESSION/wrist_intrinsics.json"

../.venv/bin/python calibration_wrist.py --config configs/wrist_left_config.json \
  extrinsics --session "$WRIST_SESSION" \
  --intrinsics "$WRIST_SESSION/wrist_intrinsics.json" \
  --output "$WRIST_SESSION/wrist_extrinsics.json"
```

采集时刚性固定完整棋盘，改变**左臂**的位置和朝向，至少绕两个不平行的轴转动，每次停稳后保存。`s` 保存，`r`/空格重新取图，`f` 将角点顺序旋转 180°，`q` 退出。仍然执行 100 ms 同步门限。内参通过后再求外参。左腕外参的 `kind` 为 `sp_vision_left_wrist_extrinsics`，`T_wrist_roll_camera` 将左相机坐标转换到 `wrist_roll_L_Link`；左右侧结果不可混用。

本文后面的 TCP 和触点验证示例使用右臂。改为左臂验证时，使用 `configs/wrist_left_config.json`、本次左腕会话中的结果、独立的左侧验证/状态路径，并在 `pivot` 和 `validate` 中使用 `--side left`。省略 `--side` 时，两条命令默认使用相机所在侧。不显式指定会话时，左相机命令使用 `data/left_wrist_camera_session/`，右相机仍使用 `data/wrist_camera_session/`。内外参输入及输出默认跟随所选的 `--session`。

## 已发布的标定结果

本地最新头部（2026-09-23）和右腕（2026-10-05）内外参 JSON 已发布到 [calibration_results](../calibration_results/README.zh-CN.md)，附来源校验值及坐标系、单位说明。两组拟合均通过内部检查，但已记录的独立触点验证未达到 10 mm 阈值（头部 14.42 mm，右腕 12.26 mm）。复用前请阅读结果说明；发布不代表硬件验收通过。

## 坐标系与几何关系

`configs/assembly.urdf` 中，每侧相机支架固定在对应的 roll 连杆：左腕为 `wrist_roll_L_Link`，右腕为 `wrist_roll_R_Link`。它与对应 pitch 连杆之间的可动 roll 关节，其局部 X 轴与 pitch 关节局部 Y 轴正交。因此应求解的常量是 **`T_wrist_roll_camera`**，即从所选腕部彩色光学坐标系到对应 roll 连杆的变换。URDF 中的数值只是名义安装参考，不是实测标定结果。对任一实测手臂状态：

```text
T_base_camera(q) = T_base_wrist_roll(q) · T_wrist_roll_camera
T_base_board = T_base_camera(q) · T_camera_board
T_wrist_pitch_camera(q_roll)
  = T_wrist_pitch_wrist_roll(q_roll) · T_wrist_roll_camera
```

`T_base_wrist_roll` 需要所选侧手臂的七个实测关节角；头部与另一侧手臂关节角不在这条 FK 链上。采集仍按名称保存双臂全部 14 个角，供审计及后续触点验证使用。除特别说明外，下文示例使用右腕。

内参必须针对所选彩色话题实际输出的图像尺寸标定。缩放后的图像需要对应分辨率的内参，不能不经缩放处理就复用原始流的 `CameraInfo`。标定期间保持图像尺寸不变。

## 准备配置并核对关节映射

```bash
cp configs/wrist_config.example.json configs/wrist_config.json
```

根据自己的 ROS 2 环境设置 `capture.host`、`ros_setup`、`ros_domain_id`、`color_topic` 和 `joint_topic`。示例主机及话题属于安装环境默认值，不代表自动发现的设备。脚本通过 SSH 连接，仅接收时间戳相差不超过 100 ms 的新图像与关节状态。ROS 2 的前四个关节名是 `abad`、`hip`、`yaw`、`knee`，URDF 对应位置写作 `proximal_pitch`、`proximal_roll`、`proximal_yaw`、`elbow`。配置中的名称列表把它们排成**头部触点验证读取的控制器 `arm_q14` 的同一 14 维顺序**：名称不同，向量顺序并未改变。采集同时保存 ROS 2 原始名称和值、以及排好顺序的向量。FK 的实物精度仍需用留出集棋盘图像和独立触碰检查。

SSH 使用 `BatchMode=yes`，需要可用的公钥登录，不会提示输入密码。若要固定使用一把密钥，避免 agent 中其他密钥触发 `Too many authentication failures`，在本地配置中设置 `capture.ssh_identity_file`，例如 `"~/.ssh/id_ed25519"`，脚本就会配合 `IdentitiesOnly=yes` 使用该密钥。相对密钥路径以配置 JSON 所在目录为基准；`null` 保持 SSH 原有的密钥选择方式。先授权对应公钥一次，提示时输入远端用户密码：

```bash
ssh-copy-id -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519.pub guest@10.192.1.4
ssh -o BatchMode=yes -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519 guest@10.192.1.4 true
python calibration_wrist.py --config configs/wrist_config.json probe
```

控制器交叉比较与 `state` 子命令都需要兼容的外部 `tron2_env` 环境。将 `configs/robot_profile.example.json` 复制为 `configs/robot_profile.json`，填写 `robot.host` 和 `robot.port`，并把 `wrist_config.json` 的 `capture.state_profile` 改为 `robot_profile.json`。

`probe` 不要求画面中有棋盘，会把同步图像和带名称的关节 JSON 保存到 `data/wrist_camera_session/`。它还会在拍照前后读取头部验证所用的同一控制器 `arm_q14`；只有手臂保持静止且 ROS 2 映射值逐项相差不超过 0.005 rad，`mapping_check.passed` 才为 `true`。控制器比较失败或不可用，不代表图像获取失败。图像与 ROS 2 关节状态的 `state_skew_ms` 是另一项检查，阈值为 100 ms。

把平整的 7×10 内角点棋盘刚性固定，实测方格边长为 0.021 m。在图像采集及触点验证期间保持其位置不变。只通过机器人已有的审核接口调整手臂，并在稳定后采样。采集不同的位置和方向，让棋盘覆盖画面不同区域，并使腕部至少绕两个不同方向转动。每张图应能看到完整棋盘；标定期间不要改变图像缩放设置。

## 采样、拟合与检查

```bash
python calibration_wrist.py --config configs/wrist_config.json \
  capture --session data/wrist_camera_session --count 40

python calibration_wrist.py --config configs/wrist_config.json \
  intrinsics --session data/wrist_camera_session

python calibration_wrist.py --config configs/wrist_config.json \
  extrinsics --session data/wrist_camera_session
```

采集窗口中，`s` 保存通过检查的图像，`f` 将棋盘角点顺序旋转 180°，`r` 或空格重新取图，`q` 退出。不加 `--append` 时，完整采集成功后覆盖该 session 的旧 `view-*`；中途退出会保留旧图。需要追加视角时加 `--append`。内参拟合复用头部流程的棋盘检测、畸变拟合、质量阈值及留出集划分。外参拟合复用 PnP 与手眼求解，但每张图都使用同步的 `T_base_wrist_roll(q)`。程序检查 URDF/MJCF 中的名义相机链，并用未参与拟合的图像检查训练所得棋盘位姿。要求结果 `passed: true`；同时检查 `training`、`holdout`、被拒绝视角及相对名义安装值的偏差。

### `wrist_intrinsics.json` 字段含义

腕部内参与头部内参由同一段代码写出，字段完全一致，逐项含义见[头部指南](head_calib.zh-CN.md)的 `head_intrinsics.json` 字段表：`schema_version`、`kind`、`passed`、`image_size`、`pattern`、`camera_matrix`（3×3 内参 `K`）、`distortion`（`[k1, k2, p1, p2, k3]`）、`rms_px`、`intrinsic_std`（`[fx, fy, cx, cy]` 标准差）、`training_views`、`training_view_rms_px`、`holdout_views`、`rejected_views`、`radial_monotonicity`、`detector`。腕部额外写两个字段，防止别的相机结果被误用到这里：

| 字段 | 含义 |
| --- | --- |
| `camera_frame` | 该结果所属的相机坐标系名，应等于配置里的 `robot.camera_frame`（`right_wrist_camera_color_optical_frame`）。 |
| `color_topic` | 标定时使用的彩色话题，应等于 `capture.color_topic`。 |

外参求解与 `select-validation` 会交叉校验这两个字段；不匹配时直接报错，不会静默沿用。

### `wrist_extrinsics.json` 字段含义

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `schema_version` | int | 结果文件结构版本。 |
| `kind` | str | 固定为 `sp_vision_right_wrist_extrinsics`。 |
| `passed` | bool | 训练集与留出集是否都满足平移/旋转残差门限。 |
| `mount_link` | str | 外参父坐标系，应为 `wrist_roll_R_Link`。 |
| `camera_frame` | str | 被标定的腕部相机坐标系。 |
| `T_wrist_roll_camera` | 4×4 | **标定结果**：`wrist_roll_R_Link` ← 腕部彩色相机，运行时应使用它。 |
| `nominal_T_wrist_roll_camera` | 4×4 | URDF 名义安装值，仅供比较。 |
| `T_base_board` | 4×4 | 固定棋盘在基座中的位姿（联合求解量）；跨次比较可判断棋盘是否被移动。 |
| `calibrated_from_nominal` | object | `translation_m` 与 `rotation_deg`（注意这里是**度**，与头部外参用弧度不同）。 |
| `training` | 数组 | 逐帧 `{view, pnp_rms_px, translation_m, rotation_rad}`。 |
| `holdout` | 数组 | 留出帧，结构同 `training`，未参与求解。 |
| `rejected` | 数组 | 因检测/同步/PnP 超限被剔除的帧 `{view, reason}`。 |
| `outliers` | 数组 | 被鲁棒剔除的自洽性离群帧 `{view, translation_m, rotation_rad}`。 |
| `mount_rotation_span_deg` | float | 腕部姿态跨度（度），判断姿态激励是否足够。 |
| `secondary_rotation_rad` | float | 旋转轴分布的次要奇异值；过小说明所有姿态几乎绕同一轴转动。 |
| `solver` | object | 与头部相同：`initial_method`、`initial_score`、`optimizer_success`、`optimizer_cost`、`method_failures`。 |
| `model_consistency` | object | 该腕部相机链的 URDF/MJCF 一致性：`passed`、`translation_m`、`rotation_deg`。 |

## 如何获得更好的标定效果

棋盘与图像质量的要求与头部流程相同（实体印刷板、卡尺实测方格边长、刚性固定不得手持、以 20°–45° 倾斜姿态为主、覆盖画面中心与边缘、避免摩尔纹和模糊）。右腕额外注意：

- 建议采集 20 帧以上的训练姿态，并让腕部绕**至少两个不平行**的轴转动；姿态跨度默认需 ≥ 20°（`min_mount_rotation_span_deg`）。
- 约束不足时程序会在求解早期就报错（`insufficient wrist orientation spread`、`nearly about one axis`），不要靠放宽门限绕过，补采姿态即可。
- 保持缩放设置不变：内参对分辨率敏感，缩放后的图像必须单独标定，不能复用原始流的 `CameraInfo`。
- 先确认内参 `passed: true` 且 `radial_monotonicity.minimum_radial_derivative > 0`，再求外参。
- 看 `calibrated_from_nominal`：偏差远大于装配公差说明求解或数据有问题，先查角点顺序与同步，而不是接受结果。
- 移动过棋盘、改变缩放、或重新拆装腕部相机后，内参与外参都要重算。
- `passed: true` 只表示离线门限通过；最终判定仍以独立触点验证为准。

## 标定右臂触点 TCP

若要重新标定 TCP，用同一支相对右腕刚性不动的尖端抵住同一个固定点，在至少四个明显不同的腕部朝向下读取实测状态。灵巧手指尖只有在所有手指关节始终保持同一姿态时才能作为尖端；状态文件不记录手指关节。每次稳定后，用 `state` 子命令只读取控制器反馈并保存 `data/wrist_camera_session/tcp/pose-01.json` 至 `pose-04.json`；该命令不发送任何运动指令：

```bash
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_session/tcp/pose-01.json
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_session/tcp/pose-02.json
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_session/tcp/pose-03.json
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_session/tcp/pose-04.json
```

每份 JSON 必须包含 `arm_q14`：按配置左臂再右臂顺序排列的十四个有限实测关节角，单位 rad，以及同步的 `head_q2` 和 `timestamp_s`。

腕部程序直接复用头部流程的固定点拟合器，输出 `wrist_roll_R_Link` 中的尖端位置：

```bash
python calibration_wrist.py --config configs/wrist_config.json \
  pivot --states data/wrist_camera_session/tcp/pose-{01,02,03,04}.json \
  --output data/wrist_camera_session/tcp/wrist_tcp_pivot.json
```

要求结果 `passed: true`，并检查 `max_residual_m`、姿态跨度和 `condition_number`。四姿态拟合只确定尖端**位置**，不确定工具朝向。只有右腕坐标系、实体探针及手指姿态完全一致时，才可复用头部流程通过的 TCP 结果，并通过 `--tcp` 显式指定。仓库不分发任何既有标定结果。

## 独立触碰验证

外参拟合后，保持棋盘在基座中固定，用腕部相机拍摄一张**不参与求解**的新图像。拍照后右臂可以移动；预测使用图像保存时同步的关节状态。选择三个分散、不共线且能用尖端接触的实体内角点：

```bash
python calibration_wrist.py --config configs/wrist_config.json \
  capture --session data/wrist_camera_validation --count 1

python calibration_wrist.py --config configs/wrist_config.json \
  select-validation --frame data/wrist_camera_validation/view-001 \
  --output data/wrist_camera_validation/wrist_selection.json
```

这条 `capture --count 1` 每次完整保存后都会用新的 `view-001` 覆盖旧验证图像；按 `q` 退出则保留旧图。重拍后必须重新运行 `select-validation`，使 `wrist_selection.json` 和 `wrist_selection.png` 对应新图；旧触点状态是否还能使用，取决于棋盘和实体角点是否保持不动。

先检查 `data/wrist_camera_validation/wrist_selection.png` 的编号是否对应将要触碰的实体角点。保持棋盘固定，用与 TCP 拟合时相同的尖端和手指姿态，按编号 1、2、3 触碰；每次稳定后用 `state` 子命令将实测状态保存到 `data/wrist_camera_validation/state-01.json` 至 `state-03.json`：

```bash
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_validation/state-01.json
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_validation/state-02.json
python calibration_wrist.py --config configs/wrist_config.json \
  state --output data/wrist_camera_validation/state-03.json
```

再用这些状态执行比较：

```bash
python calibration_wrist.py --config configs/wrist_config.json \
  validate --selection data/wrist_camera_validation/wrist_selection.json \
  --side right --tcp data/wrist_camera_session/tcp/wrist_tcp_pivot.json \
  --states data/wrist_camera_validation/state-{01,02,03}.json \
  --output data/wrist_camera_validation/wrist_validation.json
```

验证在 `base_Link` 中比较相机预测的三个角点和尖端实测位置；报告的 `passed` 才是这次独立检查的结果。TCP 内部残差和外参留出集通过都不能替代它。

外参 JSON 的 `training`、`holdout` 中，`translation_m` 以米为单位；终端汇总中的 `max_training_mm`、`max_holdout_mm` 将其换算为毫米，与头部命令一致。若三点触碰误差接近棋盘角点间距，先核对 `wrist_selection.png` 上的 1、2、3 与实际触碰顺序。只有确认物理触点后，才用 `select-validation --corner 行,列` 按真实触碰顺序重新选点并验证；不要仅根据触碰状态反推角点后宣称独立验证通过。
