# 从 Dobot M1 Pro 到可复用的 SCARA 接入方法

这是 `dobot_control` 的开发复盘，供填写[SCARA 配置工作表](../examples/scara/commissioning.yaml)时对照。
通用选择流程见[SCARA 接入指南](scara-commissioning.md)。下文的设备读数来自 2026-12-16 至 18 的分阶段试验；
现场报告固件为 `1.7.0.6-stable-2e5cb92b-2603111121`。对不同固件、控制模式或安装需重新取证。

## 一、开发路径和取舍

| 阶段 | 现场或实验发现 | 最终选择 |
| --- | --- | --- |
| 建立只读基线 | 原厂显示、控制器数组与 CAD 链顺序不能按下标直接比较；初始模型外观与实物不符 | 先统一轴身份和单位，再对照多组实测姿态；使用原厂 CAD 网格，将外观偏移与运动学分开 |
| 接入 ros2_control | 同步等待 TCP 回执会拖住管理器，反馈停更与界面断流容易被误判为同一故障 | 管理器写周期只提交一次；网络预检、等待回执移出写周期，C++17 独立收包、解码、检测时序和测速，Python 编排事务 |
| 对照 Piper 交互 | 提高 ROS 发布率、短步点动和提前入队都没有证明可覆盖当前目标 | 关节滑块、TCP 数字框和 3D 手柄只编辑草稿；预检后显式执行。需要按住移动时使用固件单轴点动 |
| 恢复单段联动和真直线 | 早期自动抬升、横移、下降和细分目标造成中间停顿；把 TCP 终点转换成关节目标并不能保证直线 | 关节请求一条 `JointMovJ`，直线请求一条 `MovL`。上层负责绕障、碰撞、路径分段、先后顺序及工装高度 |
| 切换关节控制器 | 直接转发缺少标准 Action 终态；普通定时 JTC 又会重复插补，且可能先于固件报成功 | 对关节采用单个零时刻 JTC 目标，单独绑定倍率；外层核对硬件终态并处理停止 |
| 多终端和恢复 | 外部使能、手动拖动、到位误差、失能失败和真正的控制器报警不能用同一提示处理 | 多页共享一个执行后端，分离当前使能、可发指令、实测停稳和报警。恢复只允许新请求，不继续旧任务 |

实现里程碑：[初始 ROS 接入](https://github.com/yizhongzhang1989/dobot_control/commit/4329693f440d3e7727b2e2be27a973942111507c)
→ [JTC、定位、点动和模型](https://github.com/yizhongzhang1989/dobot_control/commit/2133526b7afe49e3f8970515cbe86b31c94bdc1f)
→ [拖动示教与显式清故障](https://github.com/yizhongzhang1989/dobot_control/commit/35670322ccb909f9721ed82ec6e82d543d812df8)。
原仓库曾误拼为 `dubot_control`；新配置统一使用 `dobot_control`。

## 二、为什么不把它配置成实时伺服

[越疆四轴协议](https://github.com/Dobot-Arm/TCP-IP-Protocol-4AXis/tree/be74b056be664d1a1a0c95c89e4ecdf950ff3ecf)
区分 29999 设置／查询、30003 运动队列、30004 实时反馈。现场 30004 为 1440 字节、标称 8 ms。
没有核实该固件支持非排队、可周期覆盖的 ServoJ/ServoP。判断依据还包括以下独立真机对照：

| 问题 | 观测 | 能得出的结论 |
| --- | --- | --- |
| forward 发布够快就能跟手吗？ | 早期 J1 跟随试验约 117 Hz，268 条 ROS 消息中有 16 个不同目标，驱动实际提交 7 条运动，起动约 0.75 s | 发布率与电机跟随带宽不同；需分层计数 |
| 在第一条到位前改变目标呢？ | J4 相对目标 +3° → −1°，CP=0 和 100 均先到约 +3.002°，再到 −1° | 观察到入队而非覆盖；即使发了新目标，也仍要为旧目标的完整行程留空间 |
| 双轴点动能否代替伺服？ | 同一连接先 J3+ 再 J4+，两条应答成功。对照中 J3 制动后设备空闲，J4 变化小于静止噪声 | 这组操作不能证明同时点动；正式入口每次只允许一个方向 |
| 预先规划好的四轴序列能否连续？ | 独立低速试验 115 条目标，ACK 中位约 171 ms，平均发送约 4.33 Hz，连续运行约 27.22 s。J1/J2/J4 各变化约 46°，J3 累计约 135 mm，净位移约 27 mm | 可改善已知轨迹的衔接；不能推出实时覆盖、任意速度连续性或 J3 单向 100 mm。该试验不属于正式控制链 |

因此本机既不发布伪伺服能力，也不让 SpaceMouse 直接驱动固件队列。其他 SCARA 若有原生伺服和相应失效验证，
可以走实时分支。**不要按品牌、关节数或是否安装了 forward 控制器选择分支。**

## 三、配置对照：哪些值需要逐台核实

### 轴与工具

| 公开名称 | 原厂量 | ROS / URDF | 本机名义指令范围 | 本机到位容差 |
| --- | --- | --- | --- | --- |
| `joint1` | J1，° | revolute，rad | ±85° | 0.001 rad |
| `joint2` | J2，° | revolute，rad | ±130° | 0.001 rad |
| `joint3` | J3，mm | prismatic，m | 5–245 mm | 0.0001 m |
| `joint4` | J4，° | revolute，rad | ±360° | 0.0015 rad |

- 公开顺序和 ros2_control 命令顺序为 1、2、3、4，URDF 基座到法兰链却是 3、1、2、4。
  原厂四轴资料还覆盖其他机器人，不能从通用示例推断 J3 是角度。M1 Pro 的 J3 与法兰高度按毫米对照。
  `MActual` 是厂商原值，J3 未标定为牛顿；不将其填成标准实测推力。
- 两段水平臂各 200 mm。基座 `base_link`，工具挂接 `flange`，工作点 `tcp`，
  法兰总偏航 `J1 + J2 + J4`。工具和参考系只支持本机可实现的偏航变换，固件使用无偏置的 User 0、Tool 0。
  对针标定流程要求分散的法兰总角度，至少三组拟合和一组独立验证；无独立针尖高度时只报告 XY。
- 使用[原厂 SolidWorks 导出网格](https://github.com/Dobot-Arm/M1Pro-ROS/tree/561c9ceb55d7d94de9df6d684a05172330155354/m1pro_description)。
  肩轴原点和高度偏移只写入 visual。软件渲染按像素处理遮挡，解决壳体上错误的三角面；
  网格、碰撞体和工具标定分别管理，变更后复核几何绑定。

### 控制器与命令

先从仿真核对节点和控制器。以下命令要求已构建型号仓库及其依赖；用两个已加载同一环境、
同一隔离 DDS 域的终端，第二个终端只查询：

```bash
# 终端 A
ros2 launch dobot_control control.launch.py backend:=sim namespace:=/dobot dashboard_port:=8096
# 终端 B
ros2 control list_controllers -c /dobot/controller_manager
ros2 topic echo /dobot/joint_states --once
python3 examples/inspect_robot.py --url http://127.0.0.1:8096  # 在工具库根目录
```

M1 Pro 的独立 launch 用 `backend` 区分后端，真机默认只读。以只读方式接入真机时先核对本机
TCP/IP 二次开发模式和型号码，不能仅因看到反馈就开放写入。`allow_motion` 控制是否开放写入；
`wide_motion` 开放单轴大行程，`point_motion` 还要求大行程已开启，`native_jog` 还要求点位模式。
`workspace_file` 由上层选择，不能把某个工位试验用的 135 mm 横移高度、累计行程或简化碰撞体
固化成同型号甚至所有 SCARA 的限制。上述开关只描述这一驱动；能力以当前实例 `info` 为准。

[配置文件](https://github.com/yizhongzhang1989/dobot_control/blob/35670322ccb909f9721ed82ec6e82d543d812df8/config/ros2_controllers.yaml)
中管理器为 125 Hz。启动时状态广播器 active，两种位置控制器均 inactive，执行时互斥选择。
公开的 `N/follow_joint_trajectory` 与内部的 `N/joint_trajectory_controller/follow_joint_trajectory`
不是同一个 Action；N 表示机器人命名空间。

| 入口 | 本机实现 | 不应推断 |
| --- | --- | --- |
| 关节定位、精调单步、单轴大行程 | JTC 的一个 `time_from_start=0` 四轴位置点，驱动只触发一次 `JointMovJ` | 可接受任意多点定时实机轨迹 |
| TCP 直线 | forward 传递已核对的关节终点，驱动按保存的插补类型发送一条法兰 `MovL` | forward 本身实现了直线插补 |
| 按住点动 | forward 传递保持参考；一次 `MoveJog(方向)`，结束时 `MoveJog()`；独立输入保活和制动确认 | 连续按住需要重复向固件发运动、可同时点动多轴 |
| 仿真 | 可做带时间路点、直线和圆弧 | 真机具备相同能力 |

Humble JTC 2.54.1 回环对照中，默认 `splines` 和 `none` 对单个零时刻点都没有中间插补段。
`none` 下只给定时终点时会等待；补一个零时刻起点又可能立即给出段末参考，引发路径容差错误。
本机按单次行程加到位容差设置首采样的路径容差，终点仍用逐轴容差。JTC 可在设备仍运行时成功；
仅取消内部 Action 也可能写入未经确认的新保持值。公开取消先走硬件停止，再释放控制器。

**回环反例：** 延迟固件应答时，JTC 在约 244 ms 报成功，驱动却在约 591 ms 报应答超时。
因此上层等应用动作的终态，不能只看内部 JTC。到位需收到本条指令的匹配回执，固件空闲，
实际位置、固件目标和各轴速度满足容差，并在新鲜反馈中连续稳定 120 ms。

关节联动的 SpeedJ、AccJ 均可选 1–100% 整数，速度默认 10%；未选加速度时 J3 下降默认 3%，
其他 5%。TCP 为 SpeedL、AccL，当前直线速度选择 1–20%，含升降时还有方向上限。
这些是本型号的指令配置，不是各档已通过真机验收。倍率随单次目标绑定；应用到驱动的原子参数
交接只是一次性凭据，单独写参数不能运动。公共 Action 用默认倍率，指定倍率走型号的
`preview_point` → `submit_point` → `wait_result`。预检返回 `motion_authorized=false` 和
`collision_checked=false`；切换关节／直线类型、起点或配置改变后必须重新核对。

## 四、从故障反推验收用例

以下是不同开发阶段的实测现象和后续处理。修复用例覆盖某种条件，不表示所有现场故障都已消除。

| 现象 | 定位证据 | 配置或测试决策 |
| --- | --- | --- |
| 页面报反馈过期 | 真机只读采集中曾观察到重复帧；设备时间没有推进，TCP 仍持续到包 | 区分设备时间、到包、DDS 和浏览器刷新。本机仅对持续到包的完全重复帧采用 **超过 500 ms** 判故障；短重复不算停稳证据。断流、积压和同戳异值另判 |
| 实际已到边界却故障 | J4 目标和固件目标 360°，实测 360.002441°，JTC 已成功。旧逻辑又按 0.002° 计时 | 不二次判停。原始反馈不裁剪，正常到位容差内的越界读数仅在构造保持参考时取边界；用户目标仍受限。正负限位都测反向离开 |
| 软件误报超速 | J2 原始峰值约 185.33°/s，位置差分峰值约 180.10°/s。当时软件按标称值推算了 183.44°/s 阈值，固件无报警 | 保留两种测量，不把倍率乘样本规格当成设备保护阈值。不得因此取消真实固件保护、经验证的限速或停止判据 |
| 手动拖动后无法再动 | 上一个动作早已成功，设备进入模式 6；旧系统把每一帧都算成一次接管 | 空闲拖动按一次事件处理，让出位置接口、使旧预检失效。松手后以连续 120 ms 新鲜、空闲且稳定的实测位置建立新起点。打断在途动作不走该捷径 |
| 收到 ACK 却未起动 | J1 从约 −50.99° 请求到 14.942°，约 8.37 s、1,026 帧内固件目标和实测均留在起点，无重复帧或报警 | 记录 `start_observed`，分开处理未起动、运动中超时和应答未知。拖动后首次新定位先核实静止、清队并同步；清队失败不发目标。此次未起动的固件内因未证实 |
| TCP 指令收到 ACK 后报警 | 报警 22 为手系切换错误。另一次报警 18 时，起点距名义最大臂展约 0.26 mm，沿线 34 个固件逆解均有解，仍在起动前报警 | 先核对规划手系、同步并复核固件逆解。18 表示目标触发关节限位，不指明具体轴；接近伸直只是线索。提示重新选点，不据此自动换手系、拆段或改用 JointMovJ |
| 页面提示“反馈已恢复”但仍无法使能 | 模式 9 下停止或失能可被固件拒绝；通信恢复后驱动使能位仍可为真 | 读实际模式、使能、报警组和停止确认。显式清故障绑定本次报警，核实 `ClearError`、`ResetRobot` 和新鲜停稳反馈，不发 `Continue`。清故障、失能和使能分开操作 |
| 页面断流或提交响应丢失 | 浏览器、ROS 和固件各有自己的时钟与结果 | 按原实例、原请求或动作编号查询；无法确认就保留未知，网页重连和切换操作者不触发重发 |

可写 M1 Pro 声明 `shared_commands`，不要求各页轮流租用；驱动仍独占设备、一次只接受一个动作。
外部已使能时待稳定核验后可由新请求接入；只读观察器用 `passive_observer`，退出不接管设备。
显式停止后必须重新确认。不要把专用网络上的共享策略推广为其他机器人的默认权限。

排查时先看 `robot_mode`、`enabled`、`command_ready`、`stop_unconfirmed` 和
`controller_alarm.groups`，再按同一动作核对 `jtc_status`、`firmware_motion.acknowledged`、
`start_observed`、`positions` 与 `native_target_positions`。例如报警 18 时，失能请求曾被
控制器以 `ErrorID=-1` 拒绝；页面恢复通信，驱动仍然使能。首个报警码也可能晚于停止回执，
应按同一连接、报警时段和动作编号补记。只允许用户确认过的那一次故障被清除。

## 五、怎么复用这些验证

在[型号仓库](https://github.com/yizhongzhang1989/dobot_control/tree/35670322ccb909f9721ed82ec6e82d543d812df8)
完成构建并加载依赖后，从该仓库根目录选择空闲的本机 DDS 域，运行：

```bash
ROS_DOMAIN_ID=184 ROS_LOCALHOST_ONLY=1 bash scripts/acceptance.sh
```

- [JTC 对照及公开动作](https://github.com/yizhongzhang1989/dobot_control/blob/35670322ccb909f9721ed82ec6e82d543d812df8/tests/dds_jtc.py)、
  [点位、拖动和报警](https://github.com/yizhongzhang1989/dobot_control/blob/35670322ccb909f9721ed82ec6e82d543d812df8/tests/dds_point.py)、
  [清故障](https://github.com/yizhongzhang1989/dobot_control/blob/35670322ccb909f9721ed82ec6e82d543d812df8/tests/dds_clear_fault.py)：
  复用测试场景，不复制厂商协议。重点断言实际发令次数、原动作终态、停止后的实测状态及能否提交独立新目标。
- 另跑 `tests/dds_speed_matrix.py`，核对浏览器和 ROS 同一轴、方向与档位的端点及倍率。
  两个入口各 73 组一致是**回环证据**，不是 146 次真机速度或精度验证。
- 真机有只读启停、小幅关节、升降往返、单轴点动、部分直线及独立队列对照记录。不要把早期版本的成功
  合并为当前版本的全空间验收。清故障全流程和拖动后再次定位的修复以回环回归为依据；
  需要在对应固件、现场工具及负载下独立复测。故障记录和截图保留在部署侧，不随工具库分发。

资料：[原厂报警表](https://github.com/Dobot-Arm/TCP-IP-4Axis-Python/blob/b5f95647cfc44a60f92babf5a464d38dd1e4f72c/files/alarm_controller.json)
· [型号 ROS 契约](https://github.com/yizhongzhang1989/dobot_control/blob/35670322ccb909f9721ed82ec6e82d543d812df8/docs/ros2-control.md)
· [TCP 标定](https://github.com/yizhongzhang1989/dobot_control/blob/35670322ccb909f9721ed82ec6e82d543d812df8/docs/calibration.md)
· [通用配置与验收步骤](scara-commissioning.md)。
