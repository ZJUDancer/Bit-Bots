# 澳门赛视觉适配

新 PiPlus 运动分支的联合入口与协作边界见 [README.piplus-integration.md](README.piplus-integration.md)。

将澳门赛服务器 `See` 符号观测转换成 Bit-Bots 视觉消息。纯转换入口为
`bitbots_macao_vision.mapping.convert(raw_text)`；ROS 入口为 `vision_adapter`。

本包放在 `src/bitbots_simulation`，与现有 `bitbots_mujoco_sim` 并列。现有相机网络、
球滤波、定位和机器人硬件包保持原样，使用仓库内已有的视觉消息定义。

## 与其他同学的接口

默认数据链路：

```text
澳门赛服务器
  → 统一 TCP 客户端（底层同学维护）
  → rcss/perception_raw [std_msgs/String]
  → 本包 vision_adapter
  → balls_relative / markings_relative / 原始观测点云
  → 球滤波、定位和行为（后续共同联调）
```

`input_topic` 是当前提议的接入点，可通过参数修改，并非已与其他同学确认的最终约定。
输入必须是一条完整的服务器文本感知消息，去掉 TCP 长度头，保留 `(time (now ...))`。
不要只转发 `See` 而丢掉同周期时间，不要把二进制 RGB-D 数据塞进该 topic。

统一客户端负责每个机器人唯一的服务器连接与动作应答。本节点只订阅消息：
**不建立 TCP 连接，不生成同步应答，不发送电机指令，不发布 `/clock` 或 TF。**
多机器人时让输入、输出 topics 都处于各自 ROS namespace；`frame_id` 也应按机器人区分。

| 对接内容 | 建议责任边界 |
|---|---|
| TCP 收发、分帧、仿真时间 | 统一客户端；整包原文交给视觉 |
| See 解析、坐标轴转换、视觉消息 | 本包 |
| 机器人型号、相机外参、头部关节、TF | 与底层/机器人模型同学共同核对；本包不假设固定 TF |
| 比赛状态、步行、决策 | 其他适配模块；视觉不改这些输入输出 |
| 球滤波与定位效果 | 三人合并后共同验收 |

## 输出

| Topic | 类型 | 含义 |
|---|---|---|
| `balls_relative` | `soccer_vision_3d_msgs/BallArray` | 球中心，未给置信度时为 UNKNOWN |
| `markings_relative` | `soccer_vision_3d_msgs/MarkingArray` | L/T/X 交点；保留类别，未知 rays 留空 |
| `rcss/goalpost_points` | `sensor_msgs/PointCloud2` | 原始球门标记点，不声称是整柱或柱底 |
| `rcss/player_marker_points` | `sensor_msgs/PointCloud2` | 其他机器人实际可见部位 |
| `rcss/penalty_points` | `sensor_msgs/PointCloud2` | 罚球点，与球员 P 按结构区分 |
| `rcss/visual_observations` | `std_msgs/String` | 带标签、球队/球员身份、时间及缺失标志的 JSON |
| `rcss/vision_status` | `std_msgs/String` | 接收计数、最近输入年龄、错误和 TF 待对接状态 |

服务器极坐标先还原成相机前/左/上坐标，再转成 ROS 光学坐标：右/下/前。
输出单位为米，时间使用服务器仿真时间，默认坐标系为 PiPlus 左眼的 `dancer_camera_optical_frame`。
**这不是机身或场地坐标。** 接入滤波与定位前，需要来自正确机器人模型的 TF；
不要为消除 TF 报错把 frame 直接改成 `base_footprint`。

没有 `See` 的周期不产生空视觉帧；明确的空 `See` 才发布空视觉数组。
重复标签按多个观测保留。场线段、线掩码、交点方向、机器人和球门完整检测框不凭空构造。
服务器绝对位置与姿态真值不用于视觉输出。

现有定位器订阅 `line_mask_relative_pc`，但它原本使用密集线点。
本包允许将实际交点转成该 topic 的稀疏点云，**默认关闭**，只有设置
`publish_sparse_line_cloud:=true` 才发布。这个实验不等于已验证定位有效，
也不能与真实视觉/IPM 点云同时发布到同一 topic。

## 构建与运行

使用项目现有 Pixi 环境，不需要复制演示机器的虚拟环境或重新安装第二份消息包。
首次应先构建仓库内的视觉消息依赖，随后单独构建本包：

```bash
pixi run -e default build --packages-up-to bitbots_macao_vision --parallel-workers 2
pixi run -e default ros2 run bitbots_macao_vision vision_adapter --ros-args -p use_sim_time:=true
```

更换统一客户端输入 topic 或使用独立机器人 namespace：

```bash
pixi run -e default ros2 run bitbots_macao_vision vision_adapter --ros-args \
  -r __ns:=/robot1 -p input_topic:=rcss/perception_raw -p frame_id:=robot1/dancer_camera_optical_frame
```

此节点会等待统一客户端；单独打开后没有检测是正常等待，不会自动启动服务器或机器人。
`config/vision.yaml` 是参数示例。在共享 launch 中由负责整合的同学加载它；本次不更改公共启动文件。

```bash
pixi run -e default test --packages-select bitbots_macao_vision
pixi run -e default format
```

## 验证边界

迁移前原型已完成真实澳门赛服务器感知收发、ROS 消息序列化，以及 Ubuntu 上独立 ROS 2
发布/订阅检查。这里迁移为“统一原始感知 topic → 视觉节点”，增加了相应 ROS 回归测试；
新节点的 Pixi 构建和端到端联调仍应在 Linux 工作区执行，不能沿用原型的结果冒充本包已验证。

本次提交的本机检查：纯解析/转换测试通过，Ruff 检查与格式检查通过，Git 补丁空白检查通过。
ROS topic 回归测试已加入，但本机为 Windows、未提供项目 Linux Pixi 环境，因此跳过；
本次没有执行 Pixi 构建、仓库完整 pre-commit 或新节点的 DDS 联调。这里的便携 Python/Ruff
检查仅覆盖新包，不替代上述项目检查。合并前请在 Linux 执行前面的 Pixi 命令。

本包不包含原型的 Windows 路径、安装脚本、虚拟环境、重复上游消息、录制日志或静态演示页面。
展示观察台和录制回放继续保留在原来的本地演示目录。

## 合作顺序

1. 底层同学确认原始感知的 topic、完整消息格式以及仿真时间。
2. 在共同的机器人 namespace 内接通本节点，检查输出时间戳与 frame。
3. 模型负责人补齐相机到机身的 TF，再接球滤波。
4. 对定位器评估稀疏交点和缺失线段的影响；球门柱/机器人框是否需要转换先核对下游语义。

各自用功能分支提交；涉及公共 launch、topic、frame 或参数名称时先在变更说明中列出，
经共同确认再合入主分支。本文件的责任边界是建议，不替其他组员确认接口。

For the standalone model-only stack, set ball_tracking_frame to odom when the
ball filter uses odom. Set line_cloud_odom_frame to odom when the localizer also
needs odometry at acquisition time. The sparse cloud retains its base_footprint
coordinates and original stamp. The adapter drops expired frames without
substituting a newer transform.
