# 澳门赛适配交接：当前状态与接手步骤

更新时间：2026-12-02。本文件记录本次交接快照，后续以 Git 提交和验证记录为准。

配套分支的安装、运行和验证范围以 [澳门赛快速开始](README.md#澳门赛仿真快速开始) 为准。以下内容保留早期交接时的状态。

## 1. 从哪里接手

- 客户端仓库： https://github.com/ZJUDancer/Bit-Bots
- 本次整合分支：`feat/macao-match-integration`。
- 客户端基础提交：`712d2e012`，来自 `fix/macao-native-piplus`。
- 配套服务器仓库： https://github.com/ZJUDancer/dancer-rcssservermj
- 已测试服务器提交：`682711d15b7813739d068b9bf75e445ca7244a60`，来自服务器的 `fix/macao-native-piplus` 分支。

需要上述私有仓库的访问权限。无需使用上一位同学的电脑、虚拟机目录或临时下载服务。不要把旧澳门赛服务器分支与当前原生 PiPlus 客户端混用，也不要同时启动旧 bridge、teamplayer 和当前统一入口。

```bash
git clone https://github.com/ZJUDancer/Bit-Bots.git
cd Bit-Bots
git switch --track origin/feat/macao-match-integration
git rev-parse HEAD
```

已有仓库时先保留自己的修改，再 fetch 并切换对应分支，不要强制覆盖其他人的工作。

**本分支是可继续开发的整合快照，不是正式比赛已验收版本。主分支及其他同学分支未被本次推送替换。**

## 2. 已经实际跑到哪里

两边各一台机器人，运行两套完整自主客户端，包含感知、定位、规划、比赛行为和运动；不是手动速度演示，也不是空壳对手。

最近一轮实跑约 661.5 秒墙钟时间，服务器记录比分 2:3。双方客户端日志分别记录 20 次和 17 次踢球动作完成。这个数字表示动作流程完成，不等于每次都有效触球或射门。双方使用同一套适配框架，不代表与其他队伍的实力比较。

运行中出现倒地、起身和处罚。测试按预定时长主动停止，未完成整场比赛和上下半场切换验收。启动器退出码为零，但退出阶段仍有异常日志，不能认定清理完全正常。

两个 ROS domain 的运行检查均通过：每个 domain 的仿真时钟、原始感知、最终关节命令及裁判停止信号均只有一个发布来源。

完整依赖链此前在 Ubuntu/Pixi 编译成功，消息、DSD、运动、视觉等针对性测试执行过。**本快照还包含实跑之后补写的修改，因此不能把此前通过结果视为当前提交所有代码均已完成回归。**

原始运行日志和大型场景快照未提交仓库。上面的结果是既有测试摘要；接手者应在自己的环境重新生成日志，不依赖上一位的本地证据路径。

## 3. 统一后的结构

```text
澳门服务器
    ↕ 一台机器人一个共享 TCP 连接
bitbots_mujoco_sim：协议、时钟、关节、IMU、原始感知、关节命令发送
    ├─ bitbots_macao_vision：球、机器人、场地路标转换
    └─ bitbots_macao_match：裁判 GameState、超时停止、统一比赛入口
             ↓
已有球/机器人滤波、里程计、TF、定位、规划、比赛行为
             ↓
已有走路/踢球/起身策略 → HCM 统一关节输出 → 共享客户端
```

主要入口及修改范围：

| 目录或文件 | 职责及接手注意事项 |
| --- | --- |
| `src/bitbots_simulation/bitbots_macao_match/` | 新增比赛组合包，含配置、裁判转换、超时保护、整队启动和 domain 检查 |
| `src/bitbots_simulation/bitbots_mujoco_sim/` | 共享 TCP 和原生模型协议，避免另开重复控制器 |
| `src/bitbots_simulation/bitbots_macao_vision/` | 符号视觉转换及按采集时间变换路标点云 |
| `src/bitbots_motion/bitbots_hcm/` | 裁判停止门控和停止时保持关节姿态 |
| `src/bitbots_motion/bitbots_rl_motion/` | 推理线程限制、踢球等待退出及节点关闭处理 |
| `src/bitbots_navigation/` | IMU 坐标系、初始摆位和定位先验适配 |
| `src/bitbots_behavior/bitbots_body_behavior/` | 对方开球等待分支和参数透传 |
| `src/lib/dynamic_stack_decider/` | 修复模块加载身份冲突；这是导入库修改，后续需要考虑同步上游 |
| `scripts/start_macao_match.sh` | 单机器人入口，先检查 domain 再启动 |
| `scripts/inspect_macao_physics.py` | 只读比较物理参数，不修改服务器 |

现阶段视觉是服务器符号观测适配，不是相机图像检测复现。路标点云是稀疏交点，不能当成完整图像线条。机器人包围框只覆盖已观测部位，不推测完整身体或朝向。控制链路不使用服务器真实位置作为定位输入。

## 4. 已补齐的内容

- 服务器真实 GS 转换为标准 GameState；首包未到、异常或超时时停止，不虚构 Playing。
- 统一裁判停止输出来源，补充站立时 HCM 运动门控。
- 修正 IMU 坐标系和路标点云坐标变换，补充机器人观测接口。
- 起始摆位与定位初值使用同一份显式配置；仅 Initial 允许请求 beam，不在 Playing 自动传送救场。
- 接通原有踢球策略的启动参数，补上对方开球等待分支。
- 修正 DSD 完整模块身份，减少 beartype 缓存冲突。
- 限制 ONNX 推理线程，改善多客户端资源占用。
- 改善暂停仿真时钟时踢球流程无法响应退出的问题。

## 5. 当前尚未解决或未完成验证的内容

### 优先处理

1. **暂停及踢球过程中的倒地。** 直接保持当前姿态可能把机器人冻结在单脚支撑阶段。当前实跑仍会倒，不能把“能起身”当成运动稳定性已达标。应分别检查停止策略、动作策略和物理环境影响。
2. **定位误差与 TF 时序。** 机器人滤波仍有观测时间超前于 TF 的告警。需要记录观测丢弃情况、定位误差和恢复过程；还没有系统的真实位置对照验收。
3. **回场及半场重置。** 新增 `penalty_return_pose` 及相应定位先验还没有实跑回归。首次连接后的再次 Initial、下半场摆位与定位重置未闭环，优先检查 beam 是否只在首次收包处理。
4. **最新 TCP 退出修改。** 中断阻塞接收的 socket 关闭逻辑及其测试已经补写，尚未完成 ROS 实跑回归。最近一轮退出阶段还有 callback/context 异常，需要单独验收。

### 扩展验收范围

- 当前只验证 1 对 1，未验收完整阵容、队内通信及多机器人配合。
- 测试配置不是主办方正式配置。球队身份、名单、场地、规则、网络和端口需现场确认。
- 断连、重连、裁判停赛、处罚解除、上下半场、完整比赛结束和进程清理均需形成可重复用例。
- 不要只以 pytest、启动器退出码或一张截图认定比赛验收通过。

## 6. 物理环境与资源结论

本次读取编译后配置确认：原生环境物理步长为 2ms，所测服务器为 5ms，求解器迭代等也有差异。所测服务器每次数据交换执行 4 个子步，对应 20ms。改变步长时必须同时核对子步数及控制周期。

简单球落地/滚动对照不能证明站立或踢球策略适配完成。本轮未修改比赛服务器物理基线来获得通过结果，后续也应保留基线做可控比较。

先前低内存虚拟机双客户端运行有明显资源压力；增加分配后运行改善，但黑屏还出现过显示驱动告警，不能完全归因于 OOM。新环境应监控可用内存、交换空间和线程，避免盲目增加并行度。

## 7. 换一台电脑如何启动与验证

使用支持项目 Pixi 环境的 Linux 主机；按仓库开发说明安装 Pixi、获取依赖及必要模型，不需要复制上一位同学的虚拟机。本文不把新机器安装环境等同于已经验证成功。

在客户端仓库根目录执行：

```bash
pixi install -e default
pixi run -e default build --packages-up-to bitbots_macao_match --parallel-workers 2
```

服务器另行克隆到独立目录，切换到第 1 节的配套提交，按服务器自己的说明安装并启动。已有实跑使用的场地为 `hsl_m_26`、规则为 `mf_26`；这些是测试记录，不是正式赛事配置承诺。地址和 agent 端口使用当前服务器实际监听值，不能照搬别人机器的地址。

准备配置：

- 配置目录：`src/bitbots_simulation/bitbots_macao_match/config/`。
- 单机开发对打参考 `macao_demo_1v1.yaml`，它引用同目录的双方机器人配置。
- 正式配置从 `macao_match.example.yaml` 填写；身份、完整名单、颜色、场地、角色和摆位需与服务器一致。
- 两台开发客户端用独立 domain；换成正式名单时同步修改配置，不允许同一球员同时运行两套控制器。

先在一个终端运行共享 router：

```bash
pixi run -e default zenoh
```

另一个终端，在仓库根目录按实际服务端填写地址及端口，再启动开发 1v1：

```bash
export MATCH_HOST='填写服务器地址'
export MATCH_PORT='填写服务器agent端口'
pixi run -e default ros2 run bitbots_macao_match run_team \
  src/bitbots_simulation/bitbots_macao_match/config/macao_demo_1v1.yaml \
  --host "$MATCH_HOST" --port "$MATCH_PORT" --logs evidence/match-run
```

`run_team` 会启用定位、稀疏路标、规划、行为和踢球；队内通信默认未启用。服务器应通过自己的真实裁判流程开球，启动客户端不等于已经开赛。

运行后按实际配置的 domain 分别检查：

```bash
ROS_DOMAIN_ID=71 pixi run -e default ros2 run bitbots_macao_match check_domain --running
ROS_DOMAIN_ID=72 pixi run -e default ros2 run bitbots_macao_match check_domain --running
```

回归测试参考：

```bash
pixi run -e default test --packages-select bitbots_macao_match bitbots_macao_vision bitbots_mujoco_sim bitbots_hcm bitbots_rl_motion bitbots_body_behavior bitbots_localization_handler
```

导入 DSD 库的测试另行运行，具体依该包说明。首次构建失败先检查依赖、模型和完整日志，不要手动删除 build/install/log；遵守仓库 AGENTS.md 的 Pixi 工作流。

上述命令用于重新建立验证，不承诺在未配置好的新机器上一次成功。大场景快照及测试日志不在 Git 中；新的运行日志应保存在各自环境，不提交缓存、模型或凭据。

## 8. 下一位接手顺序与分工边界

1. 拉取本分支，记录提交号；先编译并回归最新 TCP 退出和处罚回场改动。
2. 运动方向处理停止时倒地和策略物理适用性；视觉/定位方向处理 TF 时序、观测有效率和定位误差。
3. 比赛状态方向补完整的处罚、再次 Initial、上下半场切换，并与运动方向共同检查暂停恢复。
4. 在同一配套服务器上运行完整比赛，保存双方日志、服务器状态、记分和异常统计。
5. 通过后再扩大阵容、接队内通信、替换为正式赛事配置。

各自分支从同一个整合提交开始。共享 TCP、最终关节输出、裁判停止、统一 launch 各保留一个实现；修改这些交界处先统一接口，避免各自生成第二套。不要直接合并整条同学分支而不检查重复模块和模型版本。

**交接结论：完整链路已接通，双客户端已自主运行并产生进球；稳定完整比赛尚未验收。**
