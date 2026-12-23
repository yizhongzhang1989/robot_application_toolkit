# 跨机械臂 ros2_control 接入

新设备的测量链、负载辨识、影子阻抗调度和独立复测见[轨迹精度调试指南](tracking-commissioning.md)。
固件自主插补的机器人先核实队列与覆盖语义，见[SCARA 配置指南](scara-commissioning.md)
和[M1 Pro 单点 JTC 对照](dobot-m1-pro.md)。下文的 Piper / Nero 流式配置不自动适用于此类设备。

Piper 与 Nero 的新 `control.launch.py` 使用相同的上游控制器：
`joint_state_broadcaster`、`joint_trajectory_controller`、
`forward_position_controller`。业务调用方选择机器人 namespace；关节名称、数量、
限位与能力从反馈／info 获取，不能按品牌推断。ROS domain 由工位或调用环境设置。

## 公共实现与硬件边界

`robot_application_toolkit.ros2_control.Ros2ControlTransport` 连接标准 action、topic、
controller_manager 和硬件服务，校验反馈中的关节身份。发现后的身份不可在同一会话
内变化；失序、非有限或长度不符的反馈不刷新时效。纯导入不初始化 ROS 或连接硬件。

`motion_planning.Planner` 接收机器人模型，生成关节／笛卡尔参考轨迹；
`ros2_controller.Ros2ManagedControllerMixin` 管理租约、轨迹提交、流超时与停止恢复。
真正的关节更新由 controller_manager 执行。模型、IK、SDK、协议和厂商特殊功能
仍由各机械臂库提供；这里没有工位配方、CAN 地址或品牌选择分支。

`ros_dashboard.RosDashboard` 将网页请求转为同一 ROS 控制事务；公共浏览器会话模块
负责首次操作时申请租约、续期、释放与失效处理。打开网页只读，命令失败不会重试。
独立网页进程退出不关闭机器人；一个网页的退出也不能释放另一个生产者的控制权。

Piper 使用原生 C++ `PiperSystem`，直接连接 CAN／补偿库。
`robot_python_hardware/System` 则在 controller_manager 进程中调用 Python SDK 适配器，
由 Nero 和 Dobot M1 Pro 使用。它提供 position 命令和 position/velocity/effort 状态；SDK 接收线程
只接收反馈，目标由 controller_manager 的 read/write 周期输出，不再启动旧驱动服务。
该 Python 适配器是普通 Linux 线程上的功能实现，没有硬实时延迟保证。
硬件插件按 URDF 校验反馈关节名称及顺序，整帧通过长度、有限数值和时间校验后
才更新导出的状态。错误帧关闭命令门；恢复反馈不能自行恢复运动。

纯观察适配器可在构造时声明 `passive_observer = True`，在该实例整个生命周期内
不能切换使能状态。管理器停用这类观察器时，若未授权、没有命令接口占用、没有切换
且后端不接受指令，仅结束观察，不要求外部设备停机。显式 `hardware/stop` 仍调用
后端核实结果。普通适配器即使暂时空闲或失联，也不会自动转为观察器。

## 指令与失效语义

| 需求 | 接口 |
| --- | --- |
| 直接关节目标 | `forward_position_controller/commands`，`Float64MultiArray` |
| 定时轨迹 | `joint_trajectory_controller/follow_joint_trajectory`，标准 action |
| 无结果的轨迹输入 | `joint_trajectory_controller/joint_trajectory`，标准 topic |
| 机器人反馈 | `joint_state_broadcaster/joint_states` 与应用 `state` |
| 运动取消／保持 | action cancel；硬件／应用 stop 关闭命令门并停止控制器 |
| Dashboard／应用兼容入口 | 统一 ROS 控制事务、租约与三种 servo 操作 |

默认不自动使能、运动或恢复旧任务。时长 0 且未配置速度上限时直接给出目标；
配置上限后执行按上限规划的参考。参考变化率限制不等于物理速度硬限幅。
两个运动控制器互斥。非法目标、反馈失效和带代次的应用心跳超时关闭硬件命令门，
旧目标和旧心跳不能重新打开它；恢复需要显式新操作。

标准 action/topic 没有应用租约令牌，部署方仍须协调受信 DDS 内的生产者。
Dashboard 与应用事务执行租约检查；不能把 controller_manager 资源互斥解释为
同一 topic 多个发布者之间的权限隔离。MoveIt Servo 尚未集成。

阻抗增益通过标准原子 ROS 参数服务表达，但必须由硬件声明支持：Piper 已提供
`impedance.stiffness`、`impedance.damping` 和 `freedrive.damping`；Nero 当前适配器
默认提供原生位置控制，显式 `joint_mode: impedance` 可使用前两个参数，零力拖动
尚未提供。公共 `joint_impedance.JointImpedance` 使用 SI 阻抗律及不可变增益快照；
硬件适配器声明参数 schema 并实现整批更新，由普通写周期应用，不在参数回调中
使能、改目标或输出命令。Nero 通过 SDK 的 MIT 力矩通道执行该阻抗律，已完成真机
在线更新及当前姿态附近的完整功能矩阵；使用显式实验增益及到位容差，不代表
精度、全空间稳定性或异常进程死亡后的保持保障已通过。

## 测试与当前边界

在已构建 ROS 工作空间中，选择未使用的隔离 DDS 域：

```bash
ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1 ROBOT_TEST_STANDARD_CONTROL=1 \
  ROBOT_TEST_BROWSER=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest \
  tests/test_ros2_cross_brand_ros.py tests/test_ros2_cross_brand_browser.py \
  tests/test_ros2_joint_identity.py tests/test_ros2_python_hardware_feedback.py \
  tests/test_ros2_impedance.py -q
```

Python 环境需安装 pytest、httpx、NumPy 和 Playwright/Chromium；运行前 source 工作空间
setup。测试使用真正 DDS、controller_manager、标准控制器和 Chromium；机械臂 plant
明确为仿真。相同测试参数化运行两种机器人，覆盖直接目标、定时／笛卡尔轨迹、三种
servo、非法标准指令、旧心跳、双浏览器竞争、断网停止与不重放，以及三维资源加载。

2026-12-08：8 项跨品牌 ROS 流程、3 项传输层关节身份检查、6 项浏览器用例通过；
另有 9 项实际 C++ 硬件插件异常反馈测试通过，覆盖启动身份错配、运行中错序、
无效数值／长度／时间、整帧更新及显式恢复。该组使用文件驱动的测试后端，不连接 CAN。
在仓库外对四个包执行非符号链接安装，使源码定位失效后确认导入安装副本，
21 项 ROS／浏览器／插件检查通过。安装检查依赖已声明的 ROS underlay，不是容器整机镜像验证。
Piper 真机结果与失败见其 `docs/validation.md`。Nero 已完成同目标交接、16 项真实
Dashboard 操作、3 项公共实时接口、3 项原始标准接口及正常退出保持验证，详见
`nero_control/docs/ros2-control.md`。Nero 运动测试使用显式振动观察策略，诊断报警
仍保留，不能声称振动质量已通过。普通启动拒绝与已有 legacy 驱动并行发送目标。

后续阻抗回归：32 项隔离 DDS／浏览器检查通过、1 项 Piper 通用增益编辑器检查
按设计跳过（由 Piper 原有编辑器覆盖）。包括新增的输出节拍和停止竞态检查。
Nero 的阻抗后端独立完成 19 项连续 Dashboard／实时控制功能矩阵及 3 项原始
标准接口真机检查，具体配置、失败记录、正常退出与未验收范围见其验证文档。
