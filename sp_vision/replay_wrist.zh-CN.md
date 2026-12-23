# 复用 TRON2 腕相机标定姿态

[English](replay_wrist.md) · [腕部标定](wrist_calib.zh-CN.md)

每个已接受的 `view-NNN/frame.json` 包含曝光时同步的双臂关节角。此工具按数字顺序复用所选腕的七个关节，只把新图像及其对应的实测关节角写入新的 session。示教时在两个快照之间走过的路径需要另行记录或重新规划。

在仓库的 `sp_vision` 目录和现有 Python 虚拟环境中运行。以下命令使用左腕配置。

## 查看和导出已有姿态

```bash
python -m sp_vision.replay_wrist inspect
python -m sp_vision.replay_wrist inspect --export data/left_wrist_poses.json
```

每行显示关节角（弧度）、相对上一目标的最大关节变化（度）和本地 URDF 范围检查。JSON 内含关节名和每个角度的单位。可用 `--views 1-10,12,14-20` 选组，或用 `--in-limits-only` 明确跳过超范围目标。脚本保留记录中的原始角度。

## 用原厂示教轨迹自动采集

如果已有与这组样本配套的连续轨迹，先启动采集器，再在现场控制台回放该轨迹。首次制作轨迹时，可同时开启原厂拖动示教录制与仓库原有的交互式采集，把那次生成的 session 作为之后的 `--source`。每个目标停留几秒，让相机有时间曝光和检测角点。棋盘与机器人底座的相对位置在整轮采集中都要固定。回放条件见[原厂用户手册 §4.6.3](https://www.limxdynamics.com/en/documents/852949782845591552)，轨迹管理见[SDK §3.6.10](https://www.limxdynamics.com/en/documents/856848486581276672)。

```bash
python -m sp_vision.replay_wrist watch --source data/left_wrist_camera_session --output data/left_wrist_repeat
```

`watch` 只订阅图像和关节。每一组要求关节最大偏差在默认 1° 以内，曝光前至少 0.6 秒的关节范围不超过 0.25°，并通过原始角点、面积及同步检查。程序用黑白格颜色固定角点起点，自动排序支持行列内角点数一奇一偶的棋盘（如 7×10）。通过后写入 `color.png`、`corners.png` 和 `frame.json` 并打印 `captured`。该程序超时或退出只会结束采集，原厂回放由现场控制器管理。可用 `--timeout 180` 设置每组等候时间。需要继续部分完成的一轮时，在同一布置下用相同参数加 `--resume`。

采完后，用原仓库的 `intrinsics` 和 `extrinsics` 对新的输出目录求解。导出的姿态文件和旧的 RGB 图只用于复用姿态和离线检查。
