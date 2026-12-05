# Go2 与三架 PX4 的浏览器点击导航

在浏览器中设定目标并预览路径，让 Go2 机器狗和最多三架 PX4 x500 在同一个 Gazebo 厂区中导航。四机模式默认交换空地状态、预约航路，并用仿真激光雷达识别临时障碍。

仓库可独立部署，包含点击导航、Go2 步态控制、机器人模型、仿真世界、正式三维地图和验收脚本。沿用 `uav_dog_nav2`、`uav_dog_sim` 等 ROS 包名和自定义栅格规划器。

## 日常启动

首次部署完成后，在 Ubuntu/WSL 终端运行（将路径换成自己的项目目录）：

```bash
cd ~/work/click_navigation
CLICK_NAV_GUI=false bash scripts/start_click_navigation.sh fleet
```

等终端提示服务已启动，在 Windows 浏览器打开 [http://localhost:8765](http://localhost:8765)。保持终端运行，在终端按 `Ctrl+C` 结束仿真。首次安装见下面的“从 clone 到运行”。

导入 `.world` 或 `.sdf`、生成点云、切换默认地图和调整机器人出生点，见[地图管理](MAP_MANAGEMENT.md)。

## 2026-11-26 四机导航更新

- 新增 `fleet` 模式。Go2 与三架 PX4 可在同一厂区中并发导航，依据共享状态和航路预约协调通行。队友状态过期时，Go2 停车，PX4 进入 Hold。
- 切换到 v3 厂区地图，加入仿真激光雷达动态避障和在线改道，同时改进 Go2 的转向与停稳控制。单机和双机入口继续可用。
- 在 WSL2 Ubuntu 24.04 上完成干净克隆与源码部署，10 个 ROS 包构建成功，70 项单元测试全部通过。Gazebo 实测覆盖四机并发到点、遇障改道和断流保护。 [更新记录](https://github.com/hxsdds/click_navigation/compare/b16b30a8baa7f59ad03cb12db86648b4affa23f1...a98f84f9663836fa918838fa05d8a39c2594fb00) · [验收记录](docs/VALIDATION.md)

### 从旧版升级

先在原终端按 `Ctrl+C` 停止仿真，再在已有的 `click_navigation` 目录中执行以下命令。更新会重新构建 Go2 控制器和 ROS 包。

```bash
git switch main
git pull --ff-only origin main
# 缺少 ros-jazzy-sensor-msgs-py 时，先运行 bash scripts/install_dependencies.sh
bash scripts/build.sh
source scripts/env.sh
python3 scripts/doctor.py
```

已有的 PX4 v1.17.0 和 Agent v2.4.3 运行缓存可继续使用。自检通过后使用上面的四机启动命令。

## 1. 支持环境

- Ubuntu 24.04 x86_64，ROS 2 Jazzy，Gazebo Harmonic；Windows 使用 WSL2 Ubuntu 24.04，有窗口模式使用 WSLg。
- Python 3.12、CMake、C++ 编译工具和 colcon。
- PX4 SITL `v1.17.0`，Micro XRCE-DDS Agent `v2.4.3`。匹配的 `px4_msgs` 源码已放入仓库，不另找最新版替换。
- 默认只生成点击导航需要的 6 种 PX4 消息和 VehicleCommand 服务，消息字段未修改。完整上游消息源码保留；需要其它 PX4 接口时，使用 `PX4_MSGS_FULL_BUILD=1 bash scripts/build.sh`。
- 初次获取 PX4 源码、子模块和依赖需要网络。Git 不保存外部运行二进制和本机编译产物；按下面步骤构建，或导入同版本本地运行缓存。

先按 [ROS 2 Jazzy 官方安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 安装 ROS 并配置软件源；Gazebo 参考 [Harmonic 官方安装说明](https://gazebosim.org/docs/harmonic/install_ubuntu/)。不要混用 Gazebo Classic、ROS Humble 和本项目的 Jazzy 构建产物。

**项目及依赖的完整路径必须使用英文、数字等 ASCII 字符，且不能含空格。** ROS Jazzy 的消息生成工具在中文路径（例如桌面的“新建文件夹”）下会把路径拆断，出现 `list index: 1 out of range` 和 `Inputs.idl does not exist`。请重新 clone 到 `~/work/click_navigation`；不要复制旧 `build/`、`install/`、`log/`。Linux 用户目录还可以减少 WSL `/mnt/d` 的编译开销及时间戳警告。Windows 浏览器仍可访问 WSL 中的 localhost 服务。

## 2. 从 clone 到运行

项目仓库：[hxsdds/click_navigation](https://github.com/hxsdds/click_navigation)。以下命令在 Ubuntu/WSL 的 **bash 终端**执行。

当前仓库为**公共仓库**，任何人都可以查看、下载和执行下面的 HTTPS clone 命令，**无需登录 GitHub，也无需协作者邀请**。向本仓库直接提交代码仍需仓库所有者授予写入权限并完成身份验证；其他贡献者可以通过 Fork 和 Pull Request 提交修改。不要将访问令牌写入 clone 地址、脚本或提交到仓库。

```bash
mkdir -p ~/work
cd ~/work
git clone https://github.com/hxsdds/click_navigation.git
cd click_navigation

# 推荐：按顺序安装、准备 PX4、构建、自检和测试；任一步失败会停止
bash scripts/deploy.sh

# 上面全部通过后再启动
CLICK_NAV_GUI=false bash scripts/start_click_navigation.sh fleet
```

`deploy.sh` 会使用 sudo 安装系统依赖，自动配置 Gazebo 官方软件源；ROS 2 Jazzy 需要事先安装。Agent 只启用导航所需功能，关闭不需要的 P2P，避免额外查找 `microxrcedds_client`。初次源码下载和编译可能耗时较长，不要因暂时没有输出就并行启动第二份安装。

请用普通用户运行 `deploy.sh`，不要对整个部署脚本使用 sudo。如果 PyPI 官方源下载很慢，可以只对这次部署使用[清华 PyPI HTTPS 镜像](https://mirrors.tuna.tsinghua.edu.cn/help/pypi/)，不改变全局配置：

```bash
PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple bash scripts/deploy.sh
```

下载中断时，在同一英文路径中重新执行部署命令即可复用已完成的下载和构建。若提示依赖源码版本不匹配，应先核对该目录来源，不要手工跳过版本校验。

部署失败时先处理终端里的第一个错误，再重新运行部署命令。不要同时启动旧项目的 Gazebo/PX4 或另一个点击导航实例。

### 已有同版本本地 PX4 运行缓存

如果本机已经有包含 `px4_runtime_v1.17.0` 和 `agent_system_build` 的缓存目录，可以替代上面的源码构建步骤：

```bash
bash scripts/setup_px4.sh --import /你的路径/px4_deps
bash scripts/build.sh
source scripts/env.sh
python3 scripts/doctor.py
```

导入会把所需文件**实际复制**到本项目 `_deps/`，不会建立指向原项目的链接，也不复制旧 `gz_env.sh` 中的绝对路径。仅适合同一 Ubuntu/架构以及同版本依赖。不要把 Windows 二进制当作 Linux SITL 缓存导入。

**clone 后不会得到被 Git 忽略的 `_deps/`、`build/`、`install/`，必须执行准备和构建步骤。** 是否可以跳过准备应以当前目录的 `doctor.py` 全部通过为准，不能根据别的工作空间运行成功来判断。

### 启动模式

```bash
bash scripts/start_click_navigation.sh       # Go2 + 一架 PX4
bash scripts/start_click_navigation.sh dog   # 仅 Go2
bash scripts/start_click_navigation.sh drone # 仅 PX4
CLICK_NAV_GUI=true bash scripts/start_click_navigation.sh fleet  # 同时打开 Gazebo 窗口
```

浏览器统一入口默认是 8765。四机内部使用 8766–8769，双机使用 8766–8767。可设置 `CLICK_NAV_PORT=8780` 更换浏览器入口。无窗口模式仍可从浏览器操作。Gazebo 窗口需要可用的 OpenGL 上下文。可运行 `grep GL_RENDERER ~/.gz/rendering/ogre2.log` 查看 Gazebo 实际使用的渲染器。

## 3. 浏览器怎么操作

1. 在页面顶部选择设备，等待“设备已就绪”。四机路径为 `/dog/`、`/uav1/`、`/uav2/`、`/uav3/`，`/drone/` 兼容 UAV1。
2. 点击地图，或在输入框指定 `x、y`；无人机还要指定**目标高度 z**。单位是米，坐标系为 `map`。
3. 点击“预览目标”。预览只检查和规划，不会立即运动。被占据、未知、净空不足或不连通的点会被拒绝。
4. 检查平面路线、三维航路与高度曲线，再点击“开始导航”。有窗口时可在 Gazebo 中查看实际运动，并使用“Gazebo 跟随此机器人”。
5. 以任务状态“已到达”和最终误差确认结果。点击取消后，等待“已取消”及停稳/Hold 确认。

**无人机的“查看地图高度”只改变切片，不改变目标高度。** 普通目标 z 支持 1.2–9.3 m；层间隔为 0.3 m，例如输入查看 3 m 会显示 3.00–3.30 m 层，中心约 3.15 m。map 中 z 向上，不是距屋顶的相对高度。机器狗使用地面通行约束，主要要求 XY 到达。

四机初次演示可先让 Go2 前往 `(-2.6,-6)`，或让 UAV1 前往 `(-4,-4,4)`。目标是否可用取决于当前位姿、传感器和队友航路，请先预览。

早期双机版的实测页面显示无人机到达目标 `(2,-15,3)` 时，查看切片仍为约 6 m。

![无人机浏览器导航到达示例](docs/evidence/browser_drone_overview.jpg)

## 4. 地图、控制和能力范围

- 默认地图为 `chemical_plant_v4_worldalign_v3_20261116`，由同场 Gazebo 静态碰撞几何生成。使用 0.30 m 三维网格、Go2 地面投影和净空保护层。修改世界后应重新生成、审核并发布地图，入口见 [地图与四机验收](docs/FLEET.md)。
- Go2 沿路线连续跟踪，原地大角度转弯和停车时检查四足支撑载荷与倾角。默认直行上限 0.30 m/s，偏航上限 0.10 rad/s。
- PX4 跟踪三维路线。飞行到点或取消后确认 Hold，空中的飞机会继续悬停。
- 四机默认启用并发航路预约。交叉路线按净空排队；无人机通过冲突航段后逐段释放预约。设备状态超过 1.5 秒未更新时，运行中的 Go2 停车，PX4 进入 Hold。
- 四机默认用 Go2 激光扫描和各 PX4 的三维点云。遇到障碍先停车或悬停，航路恢复通行后继续，持续受阻时尝试改道。网页的“空地通信”“航路协调”“在线障碍”面板可查看原因。
- 使用 Gazebo 仿真反馈和冻结地图，面向 SITL。四机选项、诊断和实测脚本见 [地图与四机验收](docs/FLEET.md)。

## 5. 测试与排查

```bash
source scripts/env.sh
bash scripts/test.sh
ros2 run rqt_graph rqt_graph
ros2 node info /click_navigation_dog
ros2 topic info /control_input --verbose
ros2 topic echo /dog/click_navigation/status --once
ros2 control list_controllers
```

仿真运行期间，可执行真实接口和运动测试（会让仿真机器人运动）：

```bash
python3 scripts/test_click_navigation_http.py --url http://localhost:8765/dog \
  --goals='-1,-6;-1,-3;-4,-6' --output test_artifacts/dog_acceptance.json

python3 scripts/test_click_navigation_http.py --url http://localhost:8765/drone \
  --goals='0,-4,3;0,-15,2' --output test_artifacts/drone_acceptance.json
```

上述两个测试应**先后运行**。测试包含无效目标拒绝、任务互斥、预览取消、运动取消和目标到达；取消测试自身也会产生运动。单平台模式下 URL 不加 `/dog` 或 `/drone`。

也可直接运行 `bash scripts/acceptance.sh dog`、`bash scripts/acceptance.sh drone`；不加参数时先后测试两个平台并审计轨迹。该入口用于已启动的双平台模式。

HTTP 测试完成且无人机已在空中时，可继续运行 `bash scripts/acceptance_ros.sh`，验证 Action、目标话题和执行/取消服务。不要在无人机仍位于地面时直接运行此接口套件。

实际轨迹可以独立复核：

```bash
python3 scripts/audit_click_navigation.py --platform dog \
  --acceptance test_artifacts/dog_acceptance.json --output test_artifacts/dog_audit.json
```

无人机对应使用 `--platform drone` 和无人机结果文件。检查使用正式地图和 SDF 障碍几何，并对记录轨迹作 3 cm 插值复核；这是对已执行轨迹的审计，不代表对任意目标的保证。

常见问题：

| 现象 | 检查方法 |
| --- | --- |
| `ros2` 找不到或自定义消息无法导入 | 在每个新终端执行 `source scripts/env.sh`，先完成 `build.sh` |
| 提示找不到 PX4 / Agent | 执行 `setup_px4.sh`；用 `doctor.py` 检查 `_deps` 和动态库 |
| Gazebo 无窗口 | 检查 WSLg/DISPLAY；可先设 `CLICK_NAV_GUI=false` 验证服务与仿真 |
| 已有 simulator / 端口占用 | 先在对应启动终端 Ctrl+C，避免直接关闭窗口留下进程 |
| 页面不就绪 | 查看启动器输出的 `Run logs` 路径，核对 `world.log`、`gateway.log` 和各设备日志 |
| 机器狗不走 | 确认已点击开始、控制器为 active、`/odom` 与 `/trot_state` 持续更新 |
| 无人机不执行 | 查看航路协调、空地通信和在线障碍面板，以及对应的 PX4 日志。四机状态话题示例为 `/uav1/fmu/out/vehicle_status_v1` |
| 修改世界后地图校验失败 | 世界和静态地图必须配套，重新生成并验证地图 |
| WSL 构建很慢或 clock skew | 优先在 Linux 家目录构建，减少并行度；不要复用另一路径的 install |

## 6. 项目目录与依赖版本

```text
src/uav_dog_nav2/              网页、导航节点、地图与运动核心
src/uav_dog_sim/               Gazebo 启动集成
src/quadruped_ros2_control/    必要的 Go2 模型、硬件插件与步态控制器
src/px4_msgs/                 固定提交的 PX4 ROS 2 消息定义
scripts/                      安装、构建、启动、自检与测试
worlds/                       正式厂区世界
maps/                         正式静态地图及规划网格
config/                       地图版本与仿真配置
docs/                         提取说明与验收证据
_deps/                        本地 PX4 / Agent 运行缓存，Git 忽略
test_artifacts/               本次运行日志和测试记录，Git 忽略
```

版本见 `dependencies.lock.json`，第三方来源和许可见 [THIRD_PARTY.md](THIRD_PARTY.md)。历次独立构建和测试结果见 [docs/VALIDATION.md](docs/VALIDATION.md)。
