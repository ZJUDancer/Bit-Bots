# Dancer 联调

`dancer_teamplayer.launch` 复用 Bit-Bots 原有比赛启动链。一个机器人实例使用一条 Dancer TCP 连接，用同一个客户端发布 `/clock`、关节反馈和 IMU，并发送 HCM 的电机目标。

## 单机器人接线

- 符号视觉默认开启。客户端在 `rcss/perception_raw` 发布完整的文本感知消息，保留与 `See` 同周期的 `time` 字段。
- `bitbots_macao_vision` 订阅该话题并发布 `balls_relative` 和 `markings_relative`。相机消息使用 `dancer_camera_optical_frame`，由 PiPlus 的 Dancer 专用 URDF 参数挂到 `head_pitch_link`。
- `symbolic_vision:=false` 切换到原 RGB-D 视觉链。Dancer 服务端需要启用 `--rgbd --rgbd-resolution 672x376`。只验收运动时可用 `vision:=false`。
- 符号模式下稀疏场线点云默认关闭。只有联合验证稀疏交点定位时才启用 `publish_sparse_line_cloud:=true`。

## 本机启动

先启动团队指定的 Dancer 仿真服务，再用 Linux Pixi 工作区编译并启动：

```bash
pixi run -e default build --parallel-workers 2
pixi run -e default ros2 launch bitbots_bringup dancer_teamplayer.launch \
  host:=127.0.0.1 port:=60000 team:=BitBots player:=1 \
  game_controller:=false path_planning:=false
```

上述启动参数用于单机器人接口联调。比赛联调需要启用相应模块，并确认 GameController 数据源、球队与球员编号及场地参数。多机器人还需要分别配置 ROS domain 或 namespace。完整比赛、定位精度和踢球需要独立验收。
