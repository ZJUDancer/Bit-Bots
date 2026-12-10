# Bit-Bots Software Stack

[![Build & Test](https://github.com/bit-bots/bitbots_main/actions/workflows/ci.yml/badge.svg)](https://github.com/bit-bots/bitbots_main/actions/workflows/ci.yml)
[![Code style checks](https://github.com/bit-bots/bitbots_main/actions/workflows/pre-commit.yml/badge.svg)](https://github.com/bit-bots/bitbots_main/actions/workflows/pre-commit.yml)
[![ROS Version Jazzy](https://img.shields.io/badge/ROS%20Version-Jazzy-00b8ff)](https://docs.ros.org/en/jazzy/index.html)

This git repository contains all RoboCup-related code and documentation from the Hamburg Bit-Bots team.
All code is written as individual ROS 2 packages.

## 澳门赛仿真快速开始

这套适配让两个 Bit-Bots 队伍用原生 PiPlus 接入 ZJUDancer 仿真器。当前验收目标是 **HSL Small Foundation 4v4**。
当前服务器配对和实测范围见 [正确基线适配说明](src/bitbots_simulation/bitbots_mujoco_sim/README.canonical-macao.md)；接口验证通过不等于完整比赛已经验收。
支持 Ubuntu Linux 或带 WSLg 的 WSL 2。从 Ubuntu 终端执行下面的命令。
先安装 [Pixi](https://pixi.sh/latest/installation/)，并确认你有权限克隆两个仓库。
WSL 下请把源码放在 Ubuntu 的家目录，例如 `~/src`。

首次安装需要构建客户端和创建服务端虚拟环境。下列命令使用 PiPlus 配套分支及仓库锁定的 ROS 2 Jazzy 环境。

```bash
sudo apt-get update
sudo apt-get install -y git git-lfs build-essential libglfw3 libgl1 libgl1-mesa-dri libegl1
git lfs install
mkdir -p ~/src
cd ~/src
git clone --branch feat/macao-bitbots-model https://github.com/ZJUDancer/dancer-rcssservermj.git
git clone --branch fix/macao-canonical-server-client https://github.com/ZJUDancer/Bit-Bots.git
cd Bit-Bots
pixi install -e default --locked
pixi run -e default python -m venv ../dancer-rcssservermj/.venv
../dancer-rcssservermj/.venv/bin/python -m pip install -e '../dancer-rcssservermj[ogl]'
pixi run -e default build --packages-up-to bitbots_macao_match --parallel-workers 2
```

构建完成后，在 `Bit-Bots` 根目录启动。默认加载 Small 4v4 阵容；确认客户端摆位和控制启动后，在服务器窗口按 **K**（左队）或 **J**（右队）请求开球。

```bash
pixi run -e default macao
```

- **明确选择 Small 4v4** `pixi run -e default macao --players 4`
- **Small 三人诊断阵容** `pixi run -e default macao --players 3`，仅用于减小测试规模。
- **HSL Middle Advanced 5v5** `pixi run -e default macao --players 5`，不是本次验收目标。
- **RGB-D** `pixi run -e default macao --vision-mode rgbd`。需要可用的 OpenGL/EGL 后端。
- **无显示器环境**：当前本地比赛入口需要远程显示；正确服务器没有该入口原先使用的自动开赛参数。
- **自定义服务端位置** `pixi run -e default macao --server /path/to/rcssservermj`

关掉 MuJoCo 窗口，或在启动比赛的终端按 Ctrl+C，可以退出整场比赛。
启动失败时先看终端打印的日志目录，里面有 `server.log`、`clients.log` 和每台机器人的各自日志。
默认入口使用符号视觉和本机 Cyclone DDS。

验证记录和当前限制见 [澳门赛适配说明](src/bitbots_simulation/bitbots_macao_match/README.md)。
上一个整合快照的开发记录见 [交接文档](MACAO_HANDOFF_CURRENT.md)。

<p align="center">
  <img width="30%" src="logo.png" alt="Bit-Bots Logo" />
</p>

## Installation

The workspace is managed using the [pixi](https://pixi.sh) package manager. This allows us to have reproducible builds and easy user space dependency management similar to tools like `uv` or `cargo`. This also means that no system wide ROS installation or superuser privileges are required to install or run the code.

Full step-by-step instructions for installing the Bit-Bots software stack and ROS 2 can be found in our [documentation](https://docs.bit-bots.de/meta/manual/tutorials/install_software_ros2.html).

Run the following command inside this repository to build the workspace.
All dependencies will be installed automatically.
Make sure you have [pixi](https://pixi.sh) installed.
A few optional proprietary dependencies will be needed for full functionality, see the documentation for details.

``` shell
pixi run build
```

## Using the workspace

To activate the workspace run the following command in the terminal you want to use:

``` shell
pixi shell
```

alternatively, you can run individual commands inside the workspace without activating the shell:

``` shell
pixi run <command>
```

To build the workspace, run the following command in the terminal:

``` shell
pixi run build
```

To see some predefined tasks / commands, run

``` shell
pixi task list
```

## Deploy to robots

To deploy the software to a robot, run

``` shell
pixi run deploy
```

For more information on the deployment tooling, see [this documentation](scripts/README.md).

## Run auto formatting

To format all code in the repository, run

``` shell
pixi run format
```

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for our git workflow, including branch
naming, pull requests, labels, and project triage.

## More documentation

Our documentation is hosted on [docs.bit-bots.de](https://docs.bit-bots.de/).

To stand and walk with one PiPlus on an external RCSSServerMJ server, see the
[RCSSServerMJ motion guide](src/bitbots_simulation/bitbots_mujoco_sim/README.md#run-with-the-bit-bots-motion-policy).
