# 控制器统一接口 v1.0

本规范以现有 Nero / Piper API v1 的共同接口为基础。`N` 为机器人 namespace，
例如 `/cell_a/arm_left`。控制器一启动就注册订阅和服务；没有遥操时仍可发布状态。
不得因出现订阅者或收到第一条指令而自动使能电机。

配置写入已迁移到[标准 ROS 参数服务](configuration-parameters.md)，包括 TCP、参考坐标、
运行参数和保存配置的恢复。旧 JSON 控制配置操作及直接 HTTP 配置写入已退役。

## ROS 2 必需接口

当前扩展提供 `N/control`（`robot_application_interfaces/srv/Control`）：原生 ROS 租约、
运动接受与终态查询；配置写入使用 `N/robot_interface/set_parameters_atomically`，
不经 HTTP 转发。`RosRobotClient(namespace=N)` 的
所有方法使用 ROS，旧 `(url, namespace)` 签名中的 URL 仅为兼容，不用于连接。
服务消息源定义在 `ros2/robot_application_interfaces/srv/Control.srv`，需先 colcon
构建并 source 安装环境。`RosControlServer(node, controller, control_scope=...)` 可将
新控制器的公共方法接到该接口，不要求具体型号或轴数。

事务携带 schema_version=1、request_id、server_instance、operation、payload_json、
control_token、deadline_unix。默认除读取、申请租约和外部 stop 外，修改操作要求令牌；
底层控制器继续校验互锁、参数 revision 及租约，独立执行过期保持。读 info 建立
服务实例身份；重启后拒绝旧实例，不能自动重新获得控制权。

只有控制器实现显式声明 `shared_commands = True` 才采用共享指令模式。M1 Pro 的可写
实例在 capabilities 公布 `shared_commands`，客户端将 control_token 留空，无需申请或续租。
指令冲突、显式使能、停止和运行看门狗由该控制器处理。请求不能修改服务端策略；
实例绑定、截止时间、请求去重、只读限制、参数版本校验仍然生效。

deadline 最多未来 30 秒，服务开始处理前拒绝过期请求。修改请求缓存 60 秒、最多
4096 条，同 ID 同内容返回已有结果或 IN_PROGRESS，不同内容拒绝，缓存满时拒绝
新请求。墙钟相对单调时钟偏移超过 0.5 秒时禁止新修改，标准 stop 和本地看门狗保留。
客户端不自动重试；超时为结果未知，可用 request_status(id) 查询原结果，未知不
表示未执行。状态与运动终态必须另行核对，缓存的运动接受结果不是到位证据。

`robot.fork()` 建立独立 ROS executor，保留原实例、端点和令牌，用于显式清理。
ROS 失联不回退 HTTP，未恢复的参数与失败结果由调用方保留；关闭客户端不触发动作。
这些事务不是硬实时控制，原有标准 action/topic 仍可使用，并共享控制器的控制权门控。

| 名称（相对 N） | 类型 | 方向（控制器） | 约定 |
| --- | --- | --- | --- |
| `servo_twist` | `geometry_msgs/msg/TwistStamped` | 订阅 | TCP 线速度 m/s、角速度 rad/s |
| `servo_pose` | `geometry_msgs/msg/PoseStamped` | 订阅 | TCP 绝对位姿，`base_link` |
| `servo_joints` | `sensor_msgs/msg/JointState` | 订阅 | 全部关节位置，按 name 重排 |
| `joint_states` | `sensor_msgs/msg/JointState` | 发布 | 实际反馈，含关节名 |
| `tcp_pose` | `geometry_msgs/msg/PoseStamped` | 发布 | 实际反馈计算的 TCP 位姿 |
| `state` | `std_msgs/msg/String` | 发布 | 与 HTTP state 同语义的 JSON |
| `enable` | `std_srvs/srv/SetBool` | 服务 | true 使能，false 失能；返回 success/message |
| `stop` | `std_srvs/srv/Trigger` | 服务 | 取消活动运动，保持目标，保留使能状态 |
| `follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | action server | 带时间的关节轨迹、反馈、结果及取消 |

实时命令及关节/TCP 状态采用 KEEP_LAST depth=1、BEST_EFFORT、VOLATILE。
JSON state 使用 RELIABLE depth=1、VOLATILE；service/action 采用 ROS 默认 QoS。
工具输入 Joy 使用 BEST_EFFORT depth=1，可接收上游 RELIABLE 发布。
控制器反馈频率由 info 报告；现有桥接关节/TCP 为 200 Hz，JSON state 为 20 Hz。

ROS `frame_id=base_link` 表示以基座坐标表示的 TCP 速度，`tcp` 表示以当前 TCP 坐标表示。
v1 兼容别名 `base`、`tool`；工具只发规范名称。不支持的 frame 必须拒绝，不能直接重标 frame。
多机器人 TF 树命名和变换由工位负责；本版不自动做 TF 转换。

`Joy.axes` 为上游已转换坐标的 `[vx,vy,vz,wx,wy,wz]` 归一化输入；工具不再重复上游轴交换。
默认无需按钮；可选按住模式用按钮门控，不映射使能、失能或硬件急停。

## 单位、发现和 HTTP

SI 单位：转动关节 rad、rad/s、N·m；TCP m、m/s、rad/s；四元数 `[x,y,z,w]`。
首版以转动关节机械臂为基线，移动底盘、直线关节和夹爪应另行定义能力扩展，不能隐式套用。
混合轴扩展示例见[SCARA 接入指南](scara-commissioning.md)：逐轴声明 `joint_types`，
直线轴位置、速度、力使用 m、m/s、N。仅支持单点的控制器须声明动作子集，
不能因为载入了 JTC 就宣称支持定时多点轨迹或实时流。

`GET /api/info` 必需字段：`api_version="1.0"`、`joint_names`、`joint_limits`
（逐关节 lower/upper/velocity）、`capabilities`、`control_rate_hz`、`stream_timeout`、
`feedback_timeout`、`base_frame`、`tcp_frame`、`units`。建议报告实际 TCP 偏移、模型、终点容差及超时参数。
Piper/Nero 的命名 TCP 扩展、法兰默认值、坐标修订与停稳切换见
[TCP 配置契约](tcp-configuration.md)；`frames.tool` 始终表示当前活动工具变换。
客户端按能力选择功能，不按型号或固定六轴判断。扩展字段允许存在，删除/改义需要主版本升级。

`GET /api/state` 必需字段：`joint_names`、`positions`、`velocities`、`efforts`、
`target_positions`、`tcp_pose`（position/orientation）、`enabled`、`connected`、`feedback_age`、
`mode`、`errors`、`motion`。真机应另有 `command_ready`，表明反馈、固件控制权和执行条件全部满足。

可选能力 `commanded_tcp_state` 提供 `target_tcp_pose`：由同一状态快照的
`target_positions` 计算，使用与 `tcp_pose` 相同的基座及工具坐标配置；目标尚未建立时
为 null。这是下发目标的 FK，不能代替实测 TCP 或到位判定。需要从保持目标增加微小
位移的调用方可用它避免把现有跟随偏差混入增量；仍须分别限制目标和实测运动范围。
测量值与目标分别报告，不能把目标当成实际反馈。断联/无效反馈必须明确报告，不能伪造全零或到位。

| HTTP 接口 | 请求主体或用途 |
| --- | --- |
| POST `/api/enable`, `/api/stop`, `/api/disable` | 无正文；返回状态 |
| POST `/api/stream/joints` | `{"positions":[...]}` |
| POST `/api/stream/tcp` | `{"pose":{"position":[...],"orientation":[...]}}` |
| POST `/api/stream/twist` | `{"linear":[...],"angular":[...],"frame":"base"}`；frame 为 base/tool |
| POST `/api/movej` | `{"positions":[...],"duration":2.0}`；duration 可空 |
| POST `/api/movel` | `{"pose":{...},"duration":2.0}`；可选参数见控制器 OpenAPI |
| POST `/api/movec` | `{"via":{...},"pose":{...},"duration":3.0}` |
| POST `/api/trajectory` | `{"joint_names":[...],"points":[{"positions":[...],"time_from_start":2.0}]}` |
| GET `/api/motions/{id}` | 查询规划运动终态 |
| WS `/ws/state` | 状态流 |
| WS `/ws/control` | 控制器现有持久流，type 为 joints/tcp/twist；其余字段同对应 HTTP 请求 |

错误输入返回 422，执行冲突返回 409；客户端必须保留服务端错误。
详细可选请求字段通过各控制器 `/openapi.json` 获取。首版工具客户端提供 HTTP 方法，未封装 WebSocket。

可选实验能力 `experimental_firmware_joints` 提供
`RobotClient.firmware_mode("joint_stream" | "hold" | "mit")` 及
`RobotClient.firmware_joints(positions, speed_percent=1)`，分别转发至
`POST /api/experimental/firmware-mode` 和 `/api/experimental/firmware-joints`。
调用方必须先取得独占控制权租约；客户端沿用该令牌，不隐式使能、申请租约或切换模式。
目标使用输出关节 rad，接受仅表示发布；速度百分比、增量、总范围和显式恢复规则由
提供该能力的控制器定义。它不是 v1 必需接口，也不代表任何机器人已通过硬件验收。

## 执行、时间与停止

所有输入数值必须有限；关节维度、名字、时间顺序、四元数、限位及能力在控制器中再次检查。
规划请求成功只表示接受，终态为 `succeeded`、`aborted` 或 `cancelled`，活动态为 `running`
（允许排队实现使用 `queued`）。到位必须依据有效实际反馈、误差和稳定判据，不能只用轨迹计时。
客户端等待超时只是本地错误；调用方决定是否显式 stop，关闭客户端也不改变机器人状态。

实时流接管规划的具体行为须在控制器中记录；现有 Nero/Piper 会接管，工位必须先完成控制权交接。
每个控制器独立实现单调时钟看门狗：首版推荐 0.2 s 无有效实时指令即停止推进目标并保持。
超时后不能执行缓存的旧指令。反馈失效应中止活动任务并拒绝新运动。
stop 允许后续新指令启动，因此工位需同时停掉旧生产者。失能与保持是不同操作。

ROS header 使用 ROS 时间；跨机需要同步时钟。工具拒绝零时间戳、未来或年龄超过 0.15 s 的 Joy，
并使用本地单调时钟检测接收超时。现有 Nero/Piper 桥主要依据接收时刻，尚不检查命令 header 年龄；
新控制器应增加时间戳检查并明确时钟策略，不将旧实现描述为已经满足这项增强要求。

现有 action 仅支持 stamp=0 的即时执行、全关节 positions 和可选 velocities；
不支持每请求 path/goal tolerance、非零 goal_time_tolerance、acceleration/effort 或 multi-DOF，
应明确拒绝。容差由控制器配置，不要悄悄忽略不支持的字段。

`robot_check` 是上述字段的部分静态检查，完整接入还需行为测试和现场验收。


## 可选保持增益试验

客户端的 `holding_damping`、`holding_stiffness`、`holding_stiffness_reduction`、
`restore_holding_gains` 和 `holding_gains_accept` 转发到控制器的实验性接口。

支持 `experimental_damping_derating` 的控制器另可接收
`derate_holding_damping(target_kd, native_identity, effort_limits, duration_s=30,
resume_id=None, velocity_limits=None, extend=False)`，用于已有有界保持振荡中的单轴阻尼降低。客户端显式传递六轴
力矩界限与恢复身份，不自行选择增益、重试或扩大界限；具体限值、冻结目标、
持久恢复锁和静止接受由控制器负责。ROS 操作为 `derate_holding_damping`，
HTTP 路径为 `experimental/holding-damping/derate`。不支持该能力时拒绝，
不通过普通调参、运动或 HTTP 回退代替。软件恢复完成不代表精度或接触成功。
可选 `velocity_limits` 是控制器恢复契约限定的逐轴基线范围，省略时保留默认
请求格式；客户端不据此调整普通运动设置，恢复同一事务也不能扩大该范围。
声明 `experimental_damping_derating_extension` 的控制器另外允许显式
`extend=True`，携带锁定事务 ID，从已完成但未接受的端点继续降低同一轴阻尼。
控制器必须保留最初的位置界限、保持参考和原失败记录，先持久化再执行；新端点
仍需独立静止接受。客户端默认不发送此字段，也不自动延伸或重试。
HTTP 与 ROS 均要求已有有效租约；ROS 保留实例核对、请求期限和去重，且不回退 HTTP。
不支持此能力的控制器返回明确错误，连接、导入和启动不自动调用这些方法。

具体增益范围、原生身份、持续静止观察及恢复锁由型号控制器实施。
试验完成仍须显式恢复或采用。采用请求携带试验 ID、完整目标增益及原生身份，
只有控制器验证完整试验及后续观察才可解除锁；客户端接受响应不代表已完成复核，
更不代表硬件精度、接触或生产任务验收。

## 可选局部保持参考

`hold_reference(action, native_identity, expected_actuator_target, excursion_limit_rad=0.15)`
显式转发 `capture` 或 `clear`。可选关键字 `recenter_integral` 必须为六个严格布尔值，
省略时不增加请求字段，兼容原接口；使用前核对控制器声明
`experimental_hold_reference_integral_recenter`。选定轴已有积分转入局部支撑参考，
残余积分归零；实际保持目标不变。控制器负责静止、所有权、补偿边界和持久化事务。
客户端不自动调用、重试、复位或授予运动成功，丢失响应后只读核对参考修订及操作上下文。
ROS 沿用相同租约、实例与去重语义，不回退 HTTP；该选项不是所有机器人必需的能力。

## 可选刚度与保持参考成对调整

`paired_holding_stiffness(target_kp, native_identity, effort_limits, reference_frames=None,
duration_s=4.0, resume_id=None, restore=False)` 转发到支持
`experimental_paired_holding_stiffness` 的控制器。首次请求显式携带六个独立观察的
原生报文；客户端只将字节转为 JSON 整数数组，不生成或修改报文。
恢复携带原 `resume_id`，省略报文，保持原目标、身份与限制；`restore=true` 请求沿
保存的成对序列返回原参数。控制器负责每步成对发布、有限序列持久化、逐帧监测、
发送确认及重启时按原生实际保留的位置和增益恢复。客户端不自动重试或回滚，
响应丢失后先只读核对事务状态。ROS 使用同一租约和实例核对，不回退 HTTP。
保持参考改变不重写失败运动或实测位置，也不构成精度、标定或接触验收。

## 可选阻尼与保持参考的成对更新

`paired_holding_damping(target_kd, native_identity, effort_limits, reference_frames=None,
duration_s=4.0, resume_id=None, restore=False)` 需要控制器声明
`experimental_paired_holding_damping`。HTTP 路径为 `experimental/holding-damping/paired`，
ROS 操作为 `paired_holding_damping`。它与刚度成对事务使用相同租约、实例、期限和
不自动重试的语义，但恢复记录不能混用。客户端只序列化原生报文字节，不计算补偿。
首次请求携带独立观察的六轴报文；显式恢复使用原事务 ID、原阻尼端点、身份和限制，
省略报文。`restore=true` 返回保存的原阻尼与原保持参考。控制器负责原子发布、
持久意图、原生保留值核对、逐帧监测及普通控制锁；客户端响应不验收实体停止或精度。

## 可选固定增益的保持支撑减小

`holding_effort_reduction(joint, target_equivalent_nm, native_identity, effort_limits,
reference_frames=None, duration_s=4.0, resume_id=None, restore=False)` 需要控制器声明
`experimental_holding_effort_reduction`。轴号从 1 开始，终值为带符号的原生报文
等效力矩，并非测得接触力。客户端传递请求，不自行选择轴号、补偿或卸载方向。
HTTP 路径为 `experimental/holding-effort-reduction`，ROS 操作为
`holding_effort_reduction`。租约、实例、期限和去重语义与其它控制事务一致，无 HTTP 回退。
首次请求携带六条独立观察的原生报文；显式恢复携带同一事务 ID 和全部原参数，
省略报文。`restore=true` 请求返回原支撑，不能自动重试或自动反向恢复。
控制器负责有限检查点、原生实际参考确认、逐帧监测和恢复锁。增益保持不变时仍须
验证完整参考终点；客户端响应不代表物理停车、接触或精度验收。


支持 `experimental_bounded_derating_adoption` 的控制器提供
`holding_derating_adopt(experiment_id, target_kp, target_kd, native_identity,
observation_s=300)`，对应 ROS 同名事务及 HTTP
`experimental/holding-damping/adopt-bounded`。仅对已经完成、仍锁定的降阻尼端点
申请 300–360 秒全新原始反馈观察；控制器检查逐帧峰值、位置范围、完整窗口 RMS、
电流波动、反馈新鲜度及原保持身份。它不更改增益、目标或积分，不启动轨迹。
成功状态 `adopted_bounded_hold` 只代表配置恢复，实物静止与精度验证字段仍为 false。
原 `holding_gains_accept` 的静止合同不变；缺少此能力的控制器明确拒绝，客户端
不回退 HTTP、不自动重试。中断后的再次请求必须显式发出，并从零观察完整窗口。


`Planner.cartesian(..., time_profile="s_curve")` 可显式选择分段常跃度的路径进度，
起止速度与加速度为零，归一化峰值速度/加速度/跃度为 2/5/50。
相同路径和请求峰值速度下，时长系数由默认五次曲线的 1.875 改为 2；
线、圆弧和旋转仍使用同一几何路径、IK、连续加速度关节样条及原关节位置/速度检查。
可选关节加速度限制仍会重定时，并记录实际时长和缩放；显式时长超限仍拒绝。
这只规定笛卡尔进度曲线，不保证关节跃度上限或实测速度/精度。
默认 `quintic` 行为不变；调用者通过标准关节轨迹动作执行生成的计划，
选择该参数或导入规划器本身不使能、不发送运动。
