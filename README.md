# Robot Application Toolkit

供工业工位控制系统复用的机器人通用工具库。包含统一接口规范、SpaceMouse 遥操、
Python 控制客户端、接口检查和新机器人接入指南。第一版面向 ROS 2 Humble / Ubuntu 22.04 / Python 3.10。

本仓库由第二层工位控制系统使用：不承担厂级调度、工位业务编排或型号相关驱动。
Nero、Piper、Dobot 和未来的 UR / Duco 控制器独立维护，负责第三层的运动执行和安全边界。

```mermaid
flowchart TB
    Factory[第一层：厂级调度] --> Station[第二层：工位控制系统]
    Toolkit[本仓库：通用客户端、遥操、检查工具] -.供其复用.-> Station
    Station --> Controller[第三层：Nero / Piper / Dobot / UR / Duco 控制器]
    Mouse[SpaceMouse 工具] -->|仅限支持 servo_twist 的控制器| Controller
    Controller --> Robot[机器人设备]
```

[独立 Modbus RTU 节点](docs/guides/modbus-rtu.md) 提供共享总线服务和按从站绑定的
客户端。具体设备的寄存器映射和业务逻辑由工位维护。
部署 USB-RS485、CH340 等串口设备时，可复用
[USB 串口持久授权技能和脚本](skills/usb-serial-access/SKILL.md)，默认只预览规则。

## 机器人标定与视觉

本仓库直接固定 `third_party/industry_cv` 和 `third_party/camera_calibration_toolkit`。
前者提供图像、特征、投影和重建；后者提供标定板、内参、手眼求解和原生报告。
两者都是独立仓库。控制客户端不导入标定应用或视觉依赖。

- `robot_calibration`：离线相机、手眼、工作平面、接触几何、标定会话与验证。
  [离线示例](examples/calibration/README.md) · [平面拟合命令](docs/guides/calibration.md)
- `robot_calibration_ros`：示教、同步采图、对针、工作平面和机器人扫描。
  [相机与手眼](docs/guides/ros-calibration.md) · [SCARA](docs/guides/scara.md) ·
  [平面节点](docs/guides/plane-calibration.md) · [重建](docs/guides/reconstruction-service.md) ·
  [TCP 特征点验证](docs/guides/tcp-verification.md)
- `industry_cv_interfaces` 由本仓库维护，保留已有 ROS 服务类型，避免改变 DDS 协议。
  相机驱动和 `RosImageSource` 仍由 `industry_cv_ros` 提供。

在仓库根目录初始化并选择安装范围（ROS 2 Humble 需使用兼容系统 Python 的环境）：

```bash
git submodule update --init --recursive
# 离线求解不需要 ROS 和控制器
python -m pip install ./third_party/industry_cv ./ros2/robot_calibration
# 运行 ROS 标定和示教时再安装下面的应用依赖
python -m pip install ./ros2/robot_runtime_common ./ros2/robot_status_redis ./ros2/robot_application_toolkit ./third_party/industry_cv/ros2/industry_cv_ros ./ros2/robot_calibration_ros
bash scripts/build.sh --calibration
source install/setup.bash
ros2 launch robot_calibration_ros calibration.launch.py toolkit_root:="$PWD/third_party/camera_calibration_toolkit" python:="$(command -v python)"
```

标定板参数可用 `pattern_file` 指定。工作空间中的旧会话仍可通过原 `data_dir` 读取。
独立 TCP 采样入口为 `ros2 launch robot_calibration_ros tcp_calibration.launch.py`。
启动不申请控制权；采样、求解、验证和参数生效各自独立。仅构建通用控制能力时
使用不带参数的 `bash scripts/build.sh`。

## 已实现

- 显式进程启动工具 `process_gc.freeze_startup_heap()`：在控制循环和命令入口启动前
  收集并冻结初始化对象，保持自动 GC 及其阈值。导入无副作用；启动期循环对象保留
  到进程退出，新对象仍可回收。调用方负责选择内存取舍，不能据此移除反馈看门狗。
- `Joy → TwistStamped` 遥操：100 Hz、死区、按偏转比例控制速度、回中停止、过期输入拒绝和超时处理。
- 使用现有 `/servo_twist` 接口；切换机器人只改命名空间，不导入厂商 SDK。
- 独立 Python HTTP 客户端，支持状态、使能、停止、实时目标、轨迹及等待任务完成。
- 原生 ROS 控制客户端和服务适配器：租约、参数修订、坐标、运动与恢复统一通过
  `robot_application_interfaces/srv/Control`，支持实例隔离、截止时间和请求去重，
  无 HTTP 回退；接入契约见 [interface-v1](docs/interface-v1.md)。
- `robot_check` 只读检查 API v1 快照；测试覆盖六轴和七轴真实控制器的仿真后端。
- [命名 TCP 配置](docs/tcp-configuration.md)：URDF 保留机械结构，工作点使用独立配置；
  默认法兰，支持停稳后切换及配置导出。
- [3dconnexion_ros2](https://github.com/yizhongzhang1989/3dconnexion_ros2) 作为固定版本 submodule，保留原接口和源码。

| 控制器 | 当前项目阶段 | 默认 ROS 命名空间 | 本版接入 |
| --- | --- | --- | --- |
| Nero | 开发中 | `/nero` | 复用 `--ros` 接口 |
| Piper | 测试中 | `/robot` | 复用 `--ros` 接口 |
| Dobot M1 Pro | 开发中 | `/dobot` | 四轴 SCARA，固件单点／直线／点动；不提供周期伺服 |
| UR / Duco | 待接入 | 工位配置指定 | 按统一规范实现，尚未验证 |

接入 SCARA 时，从[配置指南](docs/scara-commissioning.md)和[工作表](examples/scara/commissioning.yaml)开始。
[M1 Pro 开发复盘](docs/dobot-m1-pro.md)说明了如何区分队列与伺服、验证混合轴单位、
判断真实到位，以及处理手动拖动和控制器报警。

## 构建

```bash
git clone --recurse-submodules https://github.com/yizhongzhang1989/robot_application_toolkit.git
cd robot_application_toolkit
source /opt/ros/humble/setup.bash
# 已有仓库也可执行以下命令补齐子模块
git submodule update --init --recursive
rosdep install --from-paths ros2 third_party --ignore-src -r -y
bash scripts/build.sh
source install/setup.bash
```

`rosdep` 需先在机器上初始化。SpaceMouse 需要 `spacenavd` 和 `libspnav-dev`。
SpaceMouse Pro 按钮映射需要 `spacenavd >= 1.1`；系统旧版 0.7.1 的映射不同，
应先按[上游说明](third_party/3dconnexion_ros2/README.md)安装并在实物上检查按钮。
正式安装流程见 [SpaceMouse 系统安装](docs/spacemouse-system-install.md)。
完成 systemd 服务安装后，驱动在后台运行，不需要额外保持前台终端。

仅使用 Python 客户端，不需要 ROS：

```bash
python3 -m venv .venv
.venv/bin/pip install -e ./ros2/robot_application_toolkit
.venv/bin/python examples/inspect_robot.py --url http://127.0.0.1:18089
```

## 第一次运行：仿真 + SpaceMouse

设置 `RAT_CONTROLLER_ROOT` 为包含控制器仓库的目录；作为工位子模块使用时指向
工位的 `third_party`。不会搜索用户的 Documents 目录。
终端一启动 Nero 仿真控制器。其环境安装步骤见 Nero 仓库：

```bash
cd "$RAT_CONTROLLER_ROOT/nero_control"
source scripts/env.sh
export ROS_DOMAIN_ID=42
python -m nero_control --backend sim --ros --ros-namespace /nero --port 18089
```

终端二启动工具。双方须使用相同的 `ROS_DOMAIN_ID`、兼容的 RMW 和可通信的网络：

```bash
cd /path/to/robot_application_toolkit
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch robot_application_toolkit spacemouse.launch.py robot_namespace:=/nero
```

启动不自动使能。终端三使用相同 ROS 环境，显式使能这个仿真控制器：

```bash
ros2 service call /nero/enable std_srvs/srv/SetBool '{data: true}'
```

默认无需按钮：先让摇帽回中，再推动或扭转；偏转越大速度越高，回中发送短暂零速度，随后停止发布。
如需按住按钮模式，使用 `require_deadman:=true deadman_button:=0`（SpaceMouse Pro 的 `1` 键）。
默认线速度向量上限 0.02 m/s，角速度向量上限 0.1 rad/s。

Piper 仿真改为在其仓库执行 `python -m piper_control --backend sim --ros --port 18088`，
工具使用 `robot_namespace:=/robot`，使能服务为 `/robot/enable`。
两款控制器均先 `source scripts/env.sh`；本工具不启动 CAN 驱动。

## 检查与测试

```bash
# 已构建并 source install/setup.bash
ros2 run robot_application_toolkit robot_check --url http://127.0.0.1:18089 \
  --output .runtime/nero-check.json

# 在已激活的开发环境中安装检查工具
python -m pip install -r requirements-dev.txt
python -m ruff check .
python -m ruff format --check .
# 核心测试；source ROS 后还会运行真实 DDS 传输测试
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q --ignore=tests/calibration
# 已安装标定应用时，另测标定核心和节点
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/calibration ros2/robot_calibration_ros/tests -q

# 可选：使用两款本地控制器的仿真依赖，始终只创建 SimulationBackend
export RAT_CONTROLLER_ROOT=/path/to/controller/checkouts
source "$RAT_CONTROLLER_ROOT/nero_control/scripts/env.sh"
RAT_TEST_CONTROLLERS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
```

`robot_check` 验证响应结构和数值，不宣称控制器已具备运动安全或完成真机验收。
控制器独立负责反馈检查、运动限制、实时流看门狗和故障处理；软件 stop 不等同于硬件急停。

文档：[架构边界](docs/architecture.md) · [接口 v1](docs/interface-v1.md) ·
[遥操操作与故障定位](docs/teleoperation.md) · [新机器人接入](docs/new-robot.md) ·
[设计决策](docs/decisions.md) · [验证记录](docs/validation.md) · [贡献流程](CONTRIBUTING.md)。

```text
ros2/robot_application_toolkit/   可独立安装的 ament_python 包
  robot_application_toolkit/     客户端、检查器、遥操核心和 ROS 节点
  launch/ config/                启动文件、遥操参数和控制器清单
third_party/3dconnexion_ros2/     上游 submodule
docs/ examples/ tests/ scripts/  规范、使用示例、验证和构建入口
```

本仓库新增代码使用 Apache-2.0；子模块继续使用各自许可证，见 [NOTICE](NOTICE)。

工位实验新增的通用工具几何、夹爪、ROS 反馈及控制权租约接口见 [station-primitives](docs/station-primitives.md)。
