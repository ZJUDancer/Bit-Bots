# 澳门赛球观测 → TF → 球滤波验收

本文保留最初诊断工具的用法；当前分支、真实 ROS 回归结果及后续运行修复见 [最新交接](../../../MACAO_HANDOFF.md)。下文最初的 Windows 检查记录不代表最新验收状态。

本次接在 `feat/macao-motion-integration` 后面，只增加只读检查与球滤波的视野保护。
不更改统一 TCP 客户端、机器人 TF、运动配置或共同启动文件。

## 已确认的代码边界

- 统一客户端转发完整文本感知；视觉节点发布 `balls_relative`，消息带仿真时间。
- 联调 launch 将视觉 frame 设为 `dancer_camera_optical_frame`，专用 URDF 提供头部到相机的 TF。
- 球滤波默认将观测转换到 `odom`。因此必须检查整个 `odom → 机身 → 头部 → 相机` 链，不能只检查头部固定变换。
- 符号模式下桥接不发布 `CameraInfo`。正向球观测可在 TF 完整时更新滤波；负观测视野检查会停用。
- 滤波器即使没收到球，也会定时发布带大协方差的初始估计；看到滤波 topic 有消息不等于接通了球观测。

## 如何运行检查

先使用队友原有联调启动命令，随后在 Linux 项目工作区运行：

```bash
pixi run -e default build --packages-up-to bitbots_ball_filter --parallel-workers 2
pixi run -e default ros2 run bitbots_ball_filter ball_chain_check --ros-args \
  -p target_frame:=odom -p duration:=30.0 -p report_path:=/tmp/macao-ball-chain.json
```

检查工具只订阅视觉、滤波和相机信息，并查询 TF，不控制机器人，不修改球，不发布 TF、时钟或球估计。
它使用墙钟计时，即使 `/clock` 停止也会退出。多机器人时使用对应的 namespace；相机信息 topic
默认沿用球滤波器的绝对名称，如联调已重映射需同步设置 `camera_info_topic`。

| 报告内容 | 如何解释 |
|---|---|
| `visual_frames`、`observed_balls` | 有视觉消息，且有非空球观测 |
| `tf_success`、`last_tf_error` | 在观测自身时间能否转到目标 frame |
| `filtered_messages`、`xy_variance` | 滤波是否运行，以及输出是否仍像初始大不确定估计 |
| `recent_xy_residual_m` | 同 frame、相近仿真时间且两边最近有更新时，球观测与滤波输出的平面差；否则留空 |
| `nonempty_observation_age_wall_s` | 距离上次看到球多久；滤波继续发布不会掩盖这个值 |
| `camera_info` | 内参缺失、无效或已收到；缺失时不宣称负观测检查有效 |

残差只是诊断线索。不能由一条近似的输出推断滤波确实消费了指定观测，也不能把它当成全场定位精度。

## 最小验收顺序

1. 球在视野内：非空球观测持续到达，TF 能转到 odom，滤波位置接近转换后观测，协方差明显小于初始值。
2. 机器人转头、球不动：光学坐标改变，转换到 odom 后的位置应基本不变；误差需要实测记录，暂不规定精度合格值。
3. 球离开视野：出现空 See，最近非空观测年龄增长。只有内参及对应视野模型已核实时才检查负观测行为。
4. 球重新出现：滤波能恢复更新；记录是否被门限拒绝。
5. TF 暂不可用：明确报等待/失败，不用未经转换的光学坐标替代 odom 位置。

## CameraInfo 后续对接

不要为消除日志直接复制 Bit-Bots 真机或 RGB-D 的内参。符号 See 使用的视野裁剪模型必须先从
团队当前服务器的 PiPlus camera site、视觉生成器及其参数中核对。只有确认与针孔投影一致，
才能发布相匹配的 CameraInfo；若 See 是独立角度裁剪模型，应提供专门的视野判断，不能假称同一投影。
此分支没有新增或猜测标定值。

## 测试与状态

```bash
pixi run -e default test --packages-select bitbots_ball_filter
```

`test_visibility.py` 覆盖针孔边界、无效内参、相机平面、相机后方及非有限坐标。
`test_ball_chain_ros.py` 使用真实 BallFilter 和真实 TF 缓冲，以已知测试变换检查球更新、空帧、
重新出现及缺失 TF。该变换仅是测试夹具，不是机器人外参。

Windows 可运行纯函数测试；真实 ROS 测试必须在含生成参数模块和已编译 TF 包的 Linux Pixi 环境执行。
未执行的 ROS 测试与整机链路，不算通过。本次便携检查不替代项目 Pixi 构建和完整 pre-commit。

本次 Windows 检查：新增纯函数测试通过，Ruff 检查与格式检查通过；真实滤波/TF 测试因无 ROS 环境跳过。
未改动 Pixi 依赖或锁文件。提交以运动联调分支为基线，应先由该分支负责人合入或择取本次提交，
不要把旧的视觉演示目录复制覆盖联调工作区。
