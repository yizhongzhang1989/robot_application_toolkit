# 验证

自动化测试默认不连接真机。现场数据检查、仿真验证和真机流程结果分别记录。
[2026-11-27 结果摘要](validation/2026-11-27.json)随仓库提交，包含原始记录的 SHA-256；
完整高频记录保留在本机忽略目录 `.runtime/spacemouse-validation/`，不随源码发布。

## 2026-12-23 Modbus RTU 与 USB 串口持久授权

Ruff 0.14.7 检查和格式通过。工具库默认套件在已加载 ROS 的工位环境中
428 通过、62 跳过；含伪终端、CRC 与写权限检查、临时设备树及模拟安装。
工位隔离 DDS 和浏览器联调 4 项通过，验证串口只读、写后读回、响应丢失
不重发，以及网页与 ROS 客户端共享控制服务。源码包和 wheel 使用
`python -m build --installer uv` 构建，在仓库外验证安装后的服务入口及协议。

[USB 串口技能](../skills/usb-serial-access/SKILL.md) 通过结构校验，实机只读预览
匹配已安装的两条规则。工位曾通过实体 CH340 读回 8 路线圈，操作员确认可控制。
本次抽取未重新安装系统规则、插拔设备或切换输出，未验证冷启动及真空压力。

## 自动化检查

在仓库根目录执行：

```bash
python -m pip install -r requirements-dev.txt
python -m ruff check .
python -m ruff format --check .
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m build ./ros2/robot_application_toolkit --outdir dist
```

普通 Python 环境运行核心测试，缺少 ROS 时跳过 ROS 测试；source ROS 后额外运行
真实 DDS 传输测试。控制器仿真需要独立仓库及其依赖，显式启用：

```bash
source ~/Documents/nero_control/scripts/env.sh
RAT_TEST_CONTROLLERS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
```

本机 Nero 环境包含双方需要的仿真依赖（含 Ruckig）和 control_msgs overlay。
非默认目录可用 `RAT_CONTROLLER_ROOT` 指定两个型号仓库的父目录。
控制器测试只构造 SimulationBackend，使用 ROS domain 172；传输测试使用 171、174，
与现场 domain 0 隔离。构建使用 README 中的 colcon 命令。

覆盖：比例映射、死区和向量限幅，回中/按钮停止、输入超时及恢复门控，非法输入、时间戳、
多发布者和 namespace 隔离，HTTP 请求/错误处理，六/七/十二轴快照校验，Nero/Piper 仿真执行。

提交前已验证核心与 ROS/控制器仿真测试、三个 ROS 包构建、Python 分发包构建及安装入口。
本次提交检查结果：核心环境 30 项通过（4 项跳过），ROS/控制器仿真环境 34 项全部通过。
CI 包含格式检查、核心测试和 ROS 构建/传输测试；远端执行结果以 GitHub Actions 为准。
公共 CI 不自动获取独立控制器仓库。

## 现场结果与范围

2026-11-27，SpaceMouse Pro 六轴、按钮“1”及回中数据检查通过；Piper 的低速合成 Joy
控制流程通过。具体参数、停止观察、首次速度检查失败及后续流程验证范围见
[SpaceMouse/Piper 报告](spacemouse-piper-validation.md)。

当前无需按钮模式已通过比例输出和停止/恢复的 DDS 测试，部署比例为 20 mm/s、0.1 rad/s。
自动真机流程报告来自 2 mm/s 的按住按钮模式；不能将它表述为所有模式、速度和姿态的真机验收。

[系统安装](spacemouse-system-install.md)已验证 spacenavd v1.3.1 active/enabled、系统 libspnav
链接和实际 ROS 输入。未通过重启整台机器验证启动过程，未完成 USB 拔插、六轴方向标定、
全工作空间运动质量或外部精度测量。UR/Duco 尚未有可运行的型号控制器。

## 2026-12-02：可选运行设置客户端

增加只读 `settings()` 和显式 `configure_settings(changes, revision=...)`，复用
控制器的租约、模式、字段边界及 revision 检查，无型号分支或自动保存/应用。
39 项测试通过、2 项控制器集成跳过；Ruff 检查/格式通过。新 wheel 已在仓库外安装，
验证两个方法导出，导入不连接设备。工位局部试验仅临时修改连续停稳时间，已核验
恢复全部原值；这不是机器人运动精度、吸附或批量任务验收。


## 2026-12-04：可选保持增益事务

增加实验性阻尼、刚度、恢复及完整试验采用的公共客户端/ROS 路由。62 项测试通过、
2 项外部控制器集成跳过；新增 DDS 用隔离 domain 186 和租约检查记录器验证路径、
恢复参数及无 HTTP 回退。Ruff 检查/格式通过。wheel 和 sdist 已构建，wheel 在
仓库外安装验证导出；没有在导入验证中构造硬件后端。这些结果不等于真机增益调优通过。
