# 与新 PiPlus 运动分支整合

## 分支关系

`feat/macao-piplus-motion-adapter` 是从上游单独开发的运动分支，没有继承视觉包或旧
`feat/macao-motion-integration` 的 Dancer 客户端。树之间的差异显示视觉文件不存在，
不意味着队友删除了视觉成果。

本整合分支基于新运动分支，择取视觉适配和球滤波检查提交，再增加最小接线。
运动超时、启动姿态保护、关节映射及策略逻辑保持队友的实现。原来的两位同学分支均未修改。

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

在项目 Linux Pixi 工作区先构建相应包及依赖，启动团队指定的服务器与所需 ROS 通信后执行：

```bash
pixi run -e default build --packages-up-to bitbots_macao_vision bitbots_hcm bitbots_animation_server bitbots_rl_motion --parallel-workers 2
pixi run -e default ros2 launch bitbots_macao_vision piplus_motion_vision.launch \
  host:=127.0.0.1 port:=60000 team:=BitBots player_number:=1
```

这个入口启动真实运动策略，仿真机器人会执行 HCM 的准备动作，随后消费运动指令。
仅用于仿真；它不启动真实机器人硬件。

相机 frame 使用旧联调分支已经提供的 `dancer_camera_optical_frame`，相机固定变换也复用该分支。
这项变换尚未对照新版 PiPlus 服务器模型重新验证，联合实跑前需要核对相机安装位置、朝向与 See 的参考系。
机器人模型默认不启用这个相机分支，只有本联合入口显式启用。
若外部已有 `robot_state_publisher`，设置 `publish_robot_description:=false`，并确认外部模型
已启用同一相机分支；不要生成重复 TF。

## 目前整合到哪里

- 新运动连接完整转发感知文本，视觉读取同周期 See 和仿真时间。
- 视觉只消费 ROS topic；本节点仍不拥有连接、时钟和运动。
- robot_state_publisher 将关节反馈转换成动态头部 TF，加上复用的相机固定变换。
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

这次 Windows 可运行纯协议、转换、视野及跨包测试并解析 XML/编译 Python 语法；
上述针对性测试已全部通过。宿主机检查不替代项目 Linux Pixi 构建、测试和完整格式检查。
完整 launch、xacro 展开、实际运动和新连接到视觉的 DDS 联调尚需 Linux Pixi 工作区验证。
不要把之前不同客户端的实跑记录当作这个联合入口的验收证据。

建议队友基于这条整合分支协作，或只择取最后的接线提交（前提是已包含视觉和球滤波提交）。
合并前比较分支历史，避免把旧 Dancer 客户端作为第二个运动控制源一起启动。
