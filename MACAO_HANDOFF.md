# 澳门赛适配交接（2026-12-02）

> 当前比赛整合工作已转到 `feat/macao-match-integration`，最新接手说明见 `MACAO_HANDOFF_CURRENT.md`，实现说明见 `MACAO_MATCH_ACCEPTANCE.md`。下文保留旧审计结果，不代表当前比赛验收通过。

> 本页记录原审计分支的验收。当前 PiPlus 已迁移到 Bit-Bots 原生物理模型，启动与验收要求见 [PiPlus 联合启动](src/bitbots_simulation/bitbots_macao_vision/README.piplus-integration.md)。

## 先看结论

请从 **`feat/macao-integration-audit`** 接手。运行时修复提交是 **`e13256c2c`**；本文件所在的后续文档提交不改变运行代码。先记录 `git rev-parse HEAD`，再开始新功能分支。

当前是“单机器人运动与符号视觉的候选联调基线”，不是比赛完成版。

- Ubuntu/Pixi 中相关 **24 个包编译成功**，后续修改的 TF 库、HCM、视觉包也已分别重编译。
- 最终 **50 项针对性测试通过，无跳过，正常退出**；涉及的 10 个 Python 文件 Ruff 检查与格式检查通过。没有跑完整仓库的测试/pre-commit。
- 最新完整 ROS/HCM 链路运行 **48 秒墙钟时间**：准备姿态、站立、小速度前进、停止和全部节点正常退出完成；最大机身倾角约 **9.1°**。
- **视觉真实球观测、TF 消费时序和整场比赛仍未验收。** 收到一条球消息不足以证明来自测试球，服务器有误检机制。
- 曾实际复现 HCM 在启动动画时段错误、机器人随后倒地；修改后最新一轮正常，但没有充分的重复启动/长时间稳定性证据。

今晚按要求停止继续排查，问题留给下一位；不要把这里的短测结果改写成“保证不会倒”或“已经可以比赛”。

## 分支之间是什么关系

| 分支 | 本次取舍 |
| --- | --- |
| `feat/macao-motion-integration`（`0d27dd5e1`） | 旧 Dancer 客户端和旧整场入口未整包合入；肩部参考角、动画角度处理等有效思路择取修正 |
| `feat/macao-piplus-motion-adapter`（`e5981b543`） | 当前运动客户端基础；保留指令过期、启动姿态保持和原生策略接口 |
| `feat/macao-vision-adapter` | 已包含对应视觉包，不要再复制一套 |
| `feat/macao-ball-filter-validation` | 已包含球链路诊断及视野保护，不要重复择取相同成果 |
| `feat/macao-piplus-vision-integration` | 上一版接线基线；缺少本次实际运行发现的后续修复 |
| **`feat/macao-integration-audit`** | 接手用这条：整合取舍、模型对应修正、实际 ROS 运行修复与本文档 |

两位队友的分支和 `main` 没有被本次工作覆盖。当前没有自动合并 main，也没有创建 PR。新同学应从本分支创建自己的功能分支，再集中审阅公共接口变化。

## 当前框架

```text
澳门赛 server：MuJoCo 世界 + PiPlus 物理模型 + 感知 + 比赛规则
       ↑ 电机目标与 (syn)                 ↓ 时间、HJ、IMU、See、GS 等
       └──────── 唯一一条球员 TCP 连接 ─────────┘
                         rcssservermj_motion
                         ├─ /clock
                         ├─ joint_states（含实际腰部反馈）
                         ├─ imu/data（frame=base_link）
                         ├─ rcss/animation_joint_states → animation_server
                         └─ rcss/perception_raw → vision_adapter
                                                   ├─ balls_relative
                                                   ├─ markings_relative
                                                   └─ 原始特征点云、观测和状态

joint_states → robot_state_publisher → 机器人关节树 + 相机 TF

walk_node / mjlab_getup_node / animation_server
            → 原生运动目标话题 → HCM 仲裁 → joint_command
            → rcssservermj_motion → server
```

一个球员只允许一个 TCP 控制客户端；视觉、滤波和诊断不能另开连接控制同一个球员。HCM 继续负责运动目标仲裁，不能绕过它再启动一套直接电机控制器。

### 文件入口

| 文件/目录 | 用途 |
| --- | --- |
| `src/bitbots_simulation/bitbots_macao_vision/launch/piplus_motion_vision.launch` | **当前联合入口**：模型发布、符号视觉及新运动策略入口 |
| `src/bitbots_simulation/bitbots_mujoco_sim/launch/rcssservermj_policy.launch.py` | HCM、动画、行走/起身策略及 TCP 客户端组合；踢球明确关闭 |
| 同包 `launch/rcssservermj.launch` | 仅共享 TCP 客户端，适合检查连接/关节；不代表比赛程序 |
| 同包 `bitbots_mujoco_sim/rcssservermj_protocol.py` | TCP 长度前缀、初始化和运动感知解析 |
| 同包 `bitbots_mujoco_sim/rcssservermj_piplus.py` | 关节方向、参考角、单位转换、目标缓存和超时释放 |
| 同包 `bitbots_mujoco_sim/rcssservermj_node.py` | ROS 发布/订阅及唯一 TCP 收发循环 |
| `src/bitbots_simulation/bitbots_macao_vision/bitbots_macao_vision/` | `See` 解析、坐标转换和 ROS 消息输出；不发电机目标、时钟或 TF |
| `src/bitbots_motion/bitbots_hcm/` | C++ 回调转发/状态同步，嵌入式 Python DSD 决策 |
| `src/bitbots_robot/piplus_description/urdf/pi_plus_22dof.urdf.xacro` | ROS 运动学描述；`dancer_camera:=true` 分支同时启用服务器腰/胸链和相机 |
| `src/bitbots_world_model/bitbots_ball_filter/README.ball_chain.md` | 球观测 → TF → 滤波的检查方法；当前联合入口**没有启动滤波** |
| `src/lib/bitbots_tf_buffer/` | 本轮修复了实例上下文/析构生命周期的导入库，后续需要向其上游同步补丁 |

### 接口约定

- 感知正文是 S 表达式文本，TCP 前缀为网络字节序长度；ROS `rcss/perception_raw` 只放完整正文，不放长度前缀。
- 线上的关节角/角速度按度制处理，ROS 使用弧度/弧度每秒；视觉距离使用米。
- server 相机坐标为前/左/上，ROS optical 为右/下/前。时间戳使用同包服务器时间，不能用接收墙钟替代。
- `joint_states` 保持原生关节约定并附加实际腰部；策略按关节名选取自身需要的关节。
- `rcss/animation_joint_states` 是动画起始插值专用的等价角度分支，不能拿来替换全局 `joint_states`。
- 单机器人当前视觉 frame 是 `dancer_camera_optical_frame`；没有自动提供 `odom` 或 `map`。
- 缺少 `See` 与明确空 `See` 不同；未知置信度、缺失框和内参不应编造。
- `publish_clock` 可以关闭；一个 ROS domain 指定一个时钟来源。话题 namespace 和 TF frame 隔离尚未作为整队功能验收。

## 模型到底改了什么

**没有改**比赛服务器的 `resources/robots/PiPlus/robot.xml`，也没有替换 Bit-Bots 原生 `xml/pi_plus.xml` 的物理参数或训练权重。

已修改客户端用于 ROS TF 的 URDF/Xacro 仿真分支：补上服务器额外腰部、胸部链，以及实际腰角反馈。此前相机中立位置存在约 5.73 cm 高度差。头部到相机局部变换继续对应服务器 site。

已修复关节转换遗漏的肩部参考角，保留方向映射，并处理动画肩部整圈分支。用实际两份模型检查了关节轴、参考角以及转头/转腰时的运动学对应；实际 xacro 展开也通过。

这不意味着动力学相同。两份模型的质量、惯量、阻尼、接触和腰部自由度存在差异，策略训练时真正使用的配置仍需运控负责人核实。仅改名字/方向不能消除策略迁移差异，也不能把倒地唯一归因于 XML。

## 这轮实跑发现并处理的问题

| 问题 | 当前处理 |
| --- | --- |
| 客户端 `_clock` 覆盖 `rclpy.Node` 内部时钟，初始化参数时崩溃 | 发布器改名；补了真实节点初始化回归测试 |
| `robot_description` XML 被 launch 当 YAML 推断 | 参数显式声明 `type="str"` |
| 视野判断返回 `numpy.bool_`，违反 `bool` 运行时类型检查 | 转为内置 bool；NumPy 输入及真实滤波测试通过 |
| TF 库销毁一个实例会关闭全局 C++ ROS 上下文，测试退出段错误 | 实例独立上下文，按线程→ROS 实体→上下文顺序释放；多实例/进程退出回归通过 |
| HCM 跨线程读写可变传感器数据未同步 | C++ 加锁复制一致快照，状态使用原子变量 |
| HCM 嵌入 Python 后台回调与状态机/退出存在并发风险 | Python 回调由拥有解释器的 tick 线程有界处理，先释放节点再关上下文；最新启动/退出短测正常 |
| 视觉正常退出时重复 shutdown 报错 | 使用幂等 shutdown |

HCM 崩溃曾真实出现。以上是已做的修复和有限回归，**不是已经证明每次启动都稳定**。TF 库改动位于导入仓库，不能在下次更新 `src/lib` 时无意覆盖；也尚未发送上游 PR。

## 验证证据与边界

实际组合：Windows 上运行未改物理参数的 server（`fix/HSL_features_Macao`，`ded2a03`，MuJoCo core 4.0.1）；Ubuntu 虚拟机运行项目锁定 Pixi 环境和完整 ROS/HCM 客户端。两者经 VMware NAT 连接，无渲染。不是在 5090 上完成，也不是原生 Linux server 性能测试。

最终回归：50 项测试全部通过，含真实 ROS 消息、真实 TF/球滤波夹具、TF 库多实例销毁和客户端初始化。它们不覆盖完整比赛。完整 pre-commit 和所有仓库测试未执行。

最新完整启动短测：

| 项目 | 实测 |
| --- | --- |
| 运行时长 | 约 48 秒墙钟时间 |
| HCM | STARTUP → CONTROLLABLE/WALKING，执行前进与停止 |
| 最大倾角 | 约 9.1°，该轮未倒地 |
| 感知消息 | 2174 条，视觉帧 1087 条 |
| 最长感知间隔 | 约 79 ms，不等于已达到比赛实时性指标 |
| 停止/退出 | 该轮所有启动节点正常退出 |
| 球观测 | 仅 1 条非空球观测，不能确认来自夹具；**不算验收通过** |
| TF | 有成功查询；立即按观测时间查询时也出现未来外推错误；**消费时序仍待处理** |

不要只引用测试脚本的 `RUNTIME_SMOKE_PASSED True`：该标记只检查有限条件，不能证明球检测正确、稳定定位或比赛完成。失败轮次也已保留。

## 下一位先处理什么

1. **重复启动稳定性。** 用同一 server/权重和最新提交重复冷启动，记录 HCM 是否再次崩溃、动画是否完成、命令是否因调度延迟过期；至少包含正常退出/重启，不只看站起来一次。
2. **真实球可见性。** server 诊断确认夹具已放置，但该球的 `is_occluded` 为 true。继续核查头部控制接入、实际头部角度、camera site 与视觉遮挡几何。当前联合入口没有启动原生 head_mover；动画结束后头部目标也会按超时规则释放。这些都是待核查项，尚未认定唯一根因。不要通过关闭遮挡或注入真值假装视觉通过。
3. **TF 时序与球链路。** 保留原观测时间，采用有界等待/队列而非改成“最新 TF”；确认原生 odometry 的 IMU frame 配为 `base_link` 后，验收完整 camera→odom 链。现有夹具测试不证明整机滤波已接通。
4. 在以上现有部分有共同验收结论后，再统一分工推进裁判、定位、行为、规划、踢球、对手标准消息及多机器人。当前入口没有启动这些完整比赛模块，`kick=false`。

不要把新入口与旧 `dancer_teamplayer.launch`、旧 `dancer_bridge` 或原生仿真器叠加启动。不要直接再开整套 `teamplayer.launch`：它会重复拥有运动、模型或其他公共模块。共享 launch、模型与 TCP 文件的改动应由一名集成人统一审阅。

## 接手、构建和启动

在干净的 Git 工作区执行；有自己的改动先自行保存，不能直接 reset 覆盖：

```bash
git fetch origin
git switch -c feat/your-next-task origin/feat/macao-integration-audit
git rev-parse HEAD
pixi install -e default --locked
pixi run -e default build --packages-up-to bitbots_macao_vision bitbots_ball_filter --parallel-workers 1
```

安装的短时无输出不代表死锁；本轮降低并发后的环境安装成功用了约四分钟。不要因这个现象重装 Ubuntu、删整个 install，或重写锁文件。

三个终端分别启动 server、ROS router 和客户端。下面 server 命令假设已经有安装 server 的独立 Python 环境，且当前位于 server 仓库；不要在 Bit-Bots Pixi 环境里混装另一版本 MuJoCo。

```bash
# 终端 A：server 仓库，使用它自己的环境
.venv/bin/rcssservermj --rules mf_26 --field hsl_m_26 \
  --host 127.0.0.1 --aport 60000 --mport 60001 --sequential --realtime --no-render

# 终端 B：Bit-Bots 仓库
export ROS_DOMAIN_ID=71
pixi run -e default zenoh

# 终端 C：Bit-Bots 仓库，同一个 ROS domain
export ROS_DOMAIN_ID=71
pixi run -e default ros2 launch bitbots_macao_vision piplus_motion_vision.launch \
  host:=127.0.0.1 port:=60000 team:=BitBots player_number:=1
```

本轮 Windows server/VM client 实测使用的是 `host:=192.168.127.1 port:=61000`、监控端口 61001。这些是本机测试地址，不是比赛服务器地址。运行前与队伍对齐队名、编号、规则和场地；示例组合不自动成为澳门正式比赛配置。

联合入口会执行仿真准备动作。以下命令还会让仿真机器人前进，只在已确认的仿真实例使用：

```bash
export ROS_DOMAIN_ID=71
pixi run -e default ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.08}}'
```

停止速度发布后，当前速度超时设置会请求站立；也可单发 `'{angular: {x: 1.0}}'` 请求停止（这是本栈的 stop 标记，区别于转向用的 angular.z）。先观察 HCM 状态，再判断动作是否执行，不要仅由命令 topic 存在推断运动成功。

回归入口（先启动同一 domain 的 router）：

```bash
export ROS_DOMAIN_ID=71
bash scripts/verify_macao_integration.sh /absolute/path/to/server/src/rcsssmj/resources/robots/PiPlus/robot.xml
```

## 本机环境和证据在哪里

- Windows Git 工作区：`D:\robotcup-vm-setup\ZJUDancer-Bit-Bots`。
- Ubuntu 实跑目录：`/home/wangchuqiao/robotcup/integration-audit-807ad3910`。这是 Git archive 解出的快照，随后应用了本轮修复，**不是完整 Git checkout，不能直接 git pull**；不要凭目录后缀判断代码仍是旧提交。
- Ubuntu 原始日志：该目录的 `evidence/audit-step-*.log`、`runtime-launch.log`、`actual-ros-runtime.json`；最后两者会被下一轮覆盖，历史汇总保存在分步日志。
- Windows 回传日志：`D:\robotcup-vm-setup\logs\integration-audit-job-*.log`。步骤 10 记录启动段错误/倒地，步骤 13 记录最新完整正常运行与退出，步骤 14 记录最终回归。
- Windows 早期绕过 ROS 的诊断：`D:\robotcup-vm-setup\prototype-development-evidence\tcp-stance-audit-20261202`。只能作为协议/策略诊断，不替代完整启动实测。
- 5090 主机尚未部署、未测试；访问方式由项目持有人单独提供，本文不保存密码。

以 GitHub 当前整合分支为代码来源，拿本文件作为共同进度。接手时先复现已测部分、确认待办，再分工；不要重新拼接两条旧分支或仅依赖其他 AI 的“完成总结”。
