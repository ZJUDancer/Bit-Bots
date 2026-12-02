# 与新 PiPlus 运动分支整合

当前完整比赛组合入口见仓库根目录 `MACAO_MATCH_ACCEPTANCE.md` 及 `bitbots_macao_match/README.md`。
本页描述运动与视觉联合入口；不要同时启动它与完整比赛入口。

接手先读 [最新交接](../../../MACAO_HANDOFF.md)，取舍过程见 [整合状态](../../../MACAO_INTEGRATION_STATUS.md)。

## 分支关系

`feat/macao-piplus-motion-adapter` 是从上游单独开发的运动分支，没有继承视觉包或旧
`feat/macao-motion-integration` 的 Dancer 客户端。树之间的差异显示视觉文件不存在，
不意味着队友删除了视觉成果。

本整合分支基于新运动分支，择取视觉适配和球滤波检查提交，再增加最小接线。
运动超时、启动姿态保护及策略逻辑沿用审计分支的实现。

## 一个机器人、一条连接

```text
澳门赛服务器 (PiPlus)
  ↔ rcssservermj_motion  ← HCM / 原生运动策略
       ├─ joint_states / imu/data / clock
       └─ rcss/perception_raw (同一条完整感知文本)
               → vision_adapter
                   ├─ balls_relative
                   ├─ markings_relative
                   └─ 原始观测点云与缺失状态
```

新增 `enable_symbolic_vision` 参数，纯运动入口默认关闭，联合入口开启。只有运动反馈完整通过
校验的包才转发视觉；持续无效运动反馈沿用队友的错误处理，不另开连接绕过故障。
若要让视觉独立于运动反馈故障继续工作，需要后续共同讨论数据发布边界。

**不要同时运行旧 `dancer_bridge` 和新 `rcssservermj_motion` 来控制同一个球员。**
也不要同时启动旧的整场 `dancer_teamplayer.launch` 和本联合启动入口。

## 联合启动

当前入口用于单机器人联调，不是整队编排入口。`publish_clock` 已透传到共享客户端；同一 ROS domain
只能指定一个仿真时钟来源，其他连接应设置 `publish_clock:=false`。这不等于已支持多机器人：
整队运行还需由集成负责人统一配置各机器人 namespace、TF frame 名及动作/服务名，验证隔离后再启用。

启动包含新版 `resources/robots/PiPlus/robot.xml`、对应网格和关节重置改动的 Dancer Server。
客户端仍使用 `(init PiPlus ...)`。新版服务端使用 Bit-Bots 原生关节树和物理参数，
沿用 Dancer 的 HJ、IMU 和电机命名。线上的关节目标与反馈使用原生绝对关节角，
客户端按单位转换后把同一份 `joint_states` 提供给运动、动画和 TF。
旧版服务端仍带腰关节，会被新版客户端判为模型不匹配。

在项目 Linux Pixi 工作区先构建相应包及依赖，再启动联合入口。

```bash
pixi run -e default build --packages-up-to bitbots_macao_vision bitbots_hcm bitbots_animation_server bitbots_rl_motion --parallel-workers 2
pixi run -e default ros2 launch bitbots_macao_vision piplus_motion_vision.launch \
  host:=127.0.0.1 port:=60000 team:=BitBots player_number:=1
```

这个入口启动真实运动策略，仿真机器人会执行 HCM 的准备动作，随后消费运动指令。
仅用于仿真；它不启动真实机器人硬件。

联合入口启用 `dancer_camera`，将 `dancer_camera_optical_frame` 挂在原生 `camera_link` 下，
位姿对应 Server 的 `camera` site 和 `rgbd` 相机。普通机器人描述沿用默认的相机配置。
若外部已有 `robot_state_publisher`，设置 `publish_robot_description:=false`，并确认外部模型
已启用同一相机分支；不要生成重复 TF。

## 目前整合到哪里

- 新运动连接完整转发感知文本，视觉读取同周期 See 和仿真时间。
- 视觉只消费 ROS topic；本节点仍不拥有连接、时钟和运动。
- robot_state_publisher 将关节反馈转换成动态头部 TF，加上与原生 MuJoCo 相机对齐的固定变换。
- 稀疏交点定位输入仍默认关闭。
- 球滤波检查与视野保护代码已带入，可按球滤波包的 `README.ball_chain.md` 继续验收。

**未加入：** 场地定位、odom 来源、比赛裁判、路径规划、球滤波自动启动和自主踢球。
尤其本联合入口没有伪造 `odom → base_link`，所以球滤波整链路不能因为相机 TF 存在就视为通过。
符号 See 的 `CameraInfo` 没有核实，不套用 RGB-D 或真机内参。

## 验证

新增跨包测试让同一条完整 PiPlus 消息同时经过运动与视觉解析，检查时间一致、反馈完整、
空 See / 无 See 区别，以及坏的单个视觉观测不会破坏其他观测。

```bash
pixi run -e default pytest \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_motion.py \
  src/bitbots_simulation/bitbots_macao_vision/test/test_piplus_interop.py \
  src/bitbots_simulation/bitbots_macao_vision/test/test_mapping.py \
  src/bitbots_world_model/bitbots_ball_filter/test/test_visibility.py
```

后续已完成 Linux Pixi 构建、真实 ROS 回归、xacro 展开与完整入口短测，并修复了运行时问题。
最新结果和失败历史见交接文档；真实球可见性、TF 消费时序及长期稳定性仍未验收。
不要把之前不同客户端的实跑记录或单次短测当作完整比赛证据。

建议队友基于这条整合分支协作，或只择取最后的接线提交（前提是已包含视觉和球滤波提交）。
合并前比较分支历史，避免把旧 Dancer 客户端作为第二个运动控制源一起启动。

## 并行开发的接口与合并约定

以下是本整合分支采用的职责边界，供团队共同确认；不是已经与队友达成的分工协议。

| 对象 | 本分支中的唯一负责方 | 其他模块如何使用 |
| --- | --- | --- |
| 同一球员的 TCP 连接、同步应答、电机反馈与指令 | `rcssservermj_motion` | 通过 ROS 接口访问，不在视觉包新建客户端 |
| `rcss/perception_raw` | 同一个运动客户端 | 视觉只订阅；完整感知文本不裁剪、不重新造时间 |
| `joint_states`、`imu/data` | 运动客户端 | 机器人模型与运动模块订阅 |
| `/clock` | 同一 ROS domain 指定的一个客户端 | 其他客户端关闭时钟发布；消费者使用仿真时间 |
| `balls_relative`、`markings_relative` 与符号视觉点云 | 符号视觉节点 | 同一机器人不能同时启动另一套向相同话题发布的视觉管线 |
| 机器人关节树和相机固定 TF | 一套启用相机分支的 `robot_state_publisher` | 已由外部启动时关闭本入口的模型发布，不再添加重复静态 TF |
| `odom`、定位及场地 TF | 等待运动/定位模块明确来源 | 视觉不以零位姿或静态单位变换替代 |
| 球滤波结果 | 原有球滤波模块 | 视觉输出观测，检查工具只订阅，不另写一套同名滤波输出 |
| 裁判、行为、规划及运动策略 | 对应模块 | 本视觉适配不新增比赛控制入口 |

协议、坐标单位、frame、消息类型、时间戳、QoS 和话题名都是接口的一部分。修改这些接口时，
同一提交说明受影响的生产者、消费者与启动文件；不要只改自己包里的名字。
缺少 See 和明确空 See 必须保持区别，未知内参、置信度或 TF 不能靠猜测补齐。

协作时每个人继续在自己的功能分支开发。当前整合分支作为候选联调基线，不要求大家直接往这条分支推送。
共享客户端、机器人模型和联合 launch 属于容易重叠修改的文件，改动前先比较远端版本，
在提交说明中列明接口变化，交由团队指定的集成负责人统一接入。不要自动用 ours/theirs 覆盖冲突。

每次整合依次检查：

1. 获取最新远端历史，比较共同祖先、已有提交和实际 diff。已有依赖链优先保留；只补独立改动时择取提交，避免反复择取同一成果。
2. 文件没有冲突也要按上表核对职责。新的联合入口复用模块入口，不复制整个客户端或启动一套旧整场入口。
3. 运行协议与跨包测试；在 Linux Pixi 中构建受影响包，并验证联合启动及实际 DDS 数据流。
4. 使用 `pixi run -e default ros2 node list` 和 `pixi run -e default ros2 topic info --verbose <topic>`
   核对关键话题的发布者身份、类型与 QoS。对 `/clock`、同一机器人的原始感知和球观测检查唯一来源。
5. TF 不能按 `/tf` 的发布者总数判断冲突；应检查每个 child frame 的父节点及发布来源，
   对实际时间戳验证 camera 到 odom 的变换。启动成功、收到球消息和球滤波正确是不同验收项。

合并前附上实际执行的检查及未验证项，再通过 PR 审阅；本分支推送不会自动合并 main 或修改队友分支。
