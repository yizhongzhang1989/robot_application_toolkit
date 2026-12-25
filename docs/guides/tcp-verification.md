# TCP 特征点验证

`robot_calibration_ros.tcp_verification` 是完成系统标定后使用的通用验证科目，
包含独立 ROS node、3D/2D dashboard、视觉特征冻结、路线预览、执行进度与结果。
实现和网页不依赖任何具体工位包；标定、设备绑定和结果目录由调用方提供。

## 独立启动

安装本库的标定依赖并构建 `robot_calibration_ros` 后：

```bash
source install/setup.bash
ros2 launch robot_calibration_ros tcp_verification.launch.py mode:=sim
# 也可直接运行已安装的入口
tcp_verification_node --mode sim --station-id robot_lab --dashboard-port 8101
```

默认 `http://127.0.0.1:8101/`，ROS 接口为
`/<station_id>/tcp_verification/state`（4 Hz JSON）与
`/<station_id>/tcp_verification/cancel`（Trigger）。
演练只生成合成几何和进度，结果为 `rehearsed`，不会连接机器人或证明物理接触。
打开页面、切换设备和预览不会自动使能或执行。

“验证标定板 → 选择标定板”与标定中心共用选择器适配层，直接加载
`camera_calibration_toolkit/web/static/js/{chessboard-config,pattern-modal}.js`。
类型和参数定义来自工具库的 pattern manager，预览、单位和角点顺序由同一原生模块
生成，没有维护第二份参数表或图像生成器。调用层按当前 schema 校验类型、范围和选项，
并调用原生 JSON 加载器。每次打开选择器重新获取定义；新增类型或 Python 实现更新后，
按正常部署流程重启空闲的标定/验证节点，再刷新网页。不支持运行中热更新。

默认沿用固定相机标定时的板；可另选现场验证板并编辑/查看完整 JSON（长度单位 m）。
验证板只决定检测对象及几何，不替换相机内外参或 TCP。所有已发现类型均可选择并生成
板图；实际 TCP 识别按能力校验，不按板名称筛选。要求工具库声明平面板、提供原生 XY
平面内的有限且不重合的几何。两种原生返回约定均直接使用：有编码板返回 `ids`，
每个编号经 `generate_object_points(ids)` 还原的点须与检测顺序对应；标准棋盘格、
HALCON 等返回 `ids=None` 时，使用原生完整点序与 `generate_object_points(None)`
一一对应。不会另写检测、排序、补点或按板名分支，也不会将点序伪装成编码 ID。
记录区分 `native_ids` 和 `native_order`；后者保留 `ids=null`、`persistent_identity=false`。
访问顺序沿用 `generate_object_points()` 的完整原生点序，部分可见板仅跳过未检出的点。
直线和连续曲线路径均保持该顺序，不做最近邻或起点距离重排；页面访问序号、保存的
步骤和提交给控制器的序列保持一致。更新后重新预览，旧路线及历史记录不改写。
跨帧仍核对对应关系及同序点的实际板位；点序翻转、缺点或板位变化会要求重新预览。
部分可见的编码板沿用至少 16 点及 0.0016 m² 覆盖的要求；完整板使用其全部原生点，
至少四个非共线平面点，因此小型完整棋盘格不会被原有大板门槛排除。
重投影、板位稳定和机器人路径预检仍然适用。
更换板、尺寸或字典后必须重新预览，旧路线不能执行。每次预览和执行的 `board.pattern`
保存完整原生 JSON，摘要覆盖该定义，`board.pattern_source` 保存工具库提供方、核心源码
及该板 schema 的 SHA-256；不记录部署绝对路径。每帧保留原生对应信息，运行目录另外保存
`pattern.json`，页面可下载。源码与已加载版本不符，或预览后 schema/实现变化时拒绝旧路线。
刷新页面恢复最近一次提交预览的选择；尚未提交的表单修改不是保存的配方。
旧配方未包含 `pattern` 或其值为 null 时继续沿用相机标定板。

接口边界：新类型须由工具库原生发现/加载，并使用其现有 schema 与选择器接口。
原生检测需要满足对应板的可见性与参数要求；普通棋盘格不能仅凭局部重复方格确定
整板的唯一编号，必须完整可见，点序只用于本次特征点访问与复核。当前接口没有独立的
物理身份认证，结果记录 `independent_physical_verification=false`。重复印码、错误尺寸或检测算法自身的误识别，
仍需实物核验，软件一致性不能证明接触精度。更换 API、坐标语义或不兼容的历史 JSON
需要适配，不能承诺自动兼容。独立旧接触实验的固定字典工艺策略不参与两个 dashboard
的标定板发现或 TCP 验证。

预览在独立 Linux 进程中调用原生生成器，限制为 6 秒、额外 256 MiB 地址空间、4 秒 CPU
及 2400×2400 图像，单节点同时只生成一份。超出资源范围会给出具体错误，不按板型
推算图像尺寸，也不修改工具库。该限制只针对板图预览，不改变运动参数。

演练模式也可使用原生板几何，但板位是合成的，不会连接相机或机器人。
独立演练传入 `--camera-toolkit-root`（launch 参数 `camera_toolkit_root`），
也可从 `--config` 的 `camera_toolkit_root` 读取；本站入口通过依赖清单自动解析。

3D 复用标定页面的 Three.js/URDF 查看器资源。可复用已安装的 Piper/Nero 查看器包，
或在演练命令传入 `--viewer-assets` 指定已有 vendor 目录；硬件模式通过 `assets`
配置该目录。资源由提供方维护，工具库不复制控制器源码。缺少资源不会阻止只读参数页面，
但 3D 区域会显示加载错误。

硬件模式必须提供配置文件：

```bash
tcp_verification_node --mode hardware --config verification.json
# launch 的等价参数为 mode:=hardware config:=...，可通过 python:=... 选择视觉环境。
```

配置示例（路径相对该 JSON；现场文件不提交到工具库）：

```json
{
  "schema_version": 1,
  "station_id": "robot_lab",
  "adapter": "moveit_sequence",
  "data_dir": "runs",
  "calibration_dir": "calibration",
  "tcp_catalog": "tcp.json",
  "bindings_file": "controllers.json",
  "camera_toolkit_root": "camera_calibration_toolkit",
  "defaults": {
    "robot": "robot", "camera": "camera", "wrist": "monitor",
    "tool": "tool", "setup": "setup_1"
  },
  "overview_camera": "overview"
}
```

`controllers.json` 为
`{"station_id":"robot_lab","mode":"hardware","controllers":{"robot":"/robot"}}`。
兼容旧的 `m1_point_controllers` 键；设备声明本身不能替代显式绑定。
配置 `ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY=1` 后使用既有设备服务，节点不管理其生命周期。

`calibration_dir` 使用 `robot_runtime_common.calibration_catalog.CalibrationCatalog` 的
不可变版本与 `active.json`；`tcp_catalog` 使用 `TcpCatalog` 的已登记工具与标定来源。
目录、schema 和摘要算法保持原格式。`assets` 可按机器人 ID 配置 `model`、
`model_file`、`vendor`、`dashboard`，也可使用设备提供的 ROS 模型。

## 操作与结果

选择机器人、定位相机、监视相机、工具和安装批次。TCP 相对特征点的距离以 mm 表示，
沿机器人基座 Z：正值在上方，零到点，负值在下方。工具可以是刚性的；页面没有吸嘴探测模式。
四阶段（转移、接近、抬升、返回）的速度和加速度均可请求 1–100%，控制器预检决定可执行性。
控制器能力、请求值和实际反馈分开显示，不用请求值填补缺失反馈。
读取控制器范围或完成预览后，可展开“所选控制器的路径与执行能力”，查看路径类型、
段数容量、连续连接、时间语义、碰撞检查、反馈来源及停止语义。M1 原生队列和
Piper 当前驱动样条规划均不表示已经运行完整 MoveIt 2/Pilz。
倍率反馈显示实际观测集合，例如 `{50, 100}%`，包含末段；不把混合值缩成一个倍率。

点间路径可选 `straight`（原三段直线，默认）或 `rounded`（连续曲线）。旧配置缺少
`path_mode` 时仍使用直线。曲线保留接近特征点的下半程竖直运动，上半程以相切圆弧
连接，中央圆弧经过原转移高度；高度不同的相邻点会延长较短的竖直段。工具姿态和
特征点访问顺序保持一致，3D 预览绘制完整几何。特征点精确到位后沿 Z 换向，换向
瞬间速度必须为零，但没有程序定时停留，也不等待主机逐点发令。

通用后端要求实际控制器声明 MoveIt sequence 的 LIN/CIRC、相切过渡和实测证据能力。
M1 驱动内部使用原生 `Arc`
和 `MovL`，相切连接为 CP=100，特征点和最终返回为 CP=0。驱动提前发送有界数量的
后续段；整条路径、速率和 CP 均绑定到一次性签名，保留 ROS 控制权、页面心跳及
ResetRobot 停止和恢复。未知写入结果不重发，不将曲线降级为直线执行。

M1 固件反馈没有当前执行段编号，因此段归属来自实测几何；过渡点使用最近实测样本
并保留偏差，不能把圆弧接点当作已停稳位置。精确特征点与最终返回仍需要实测到位；
缺测不由目标坐标或固件 ACK 补全；未观测到特征点时，不得跳到与下降段重合的后续路径。

旧 M1 专用执行后端在 2026-12-24 的真机验证分别以 10/10、100/100 速度/加速度完成 24 点、121 段，
运动用时约 69.31 秒和 25.14 秒。96 个连续接点均有非零通过速度，100/100 下 23 个
转移拱顶的编码器 Z 高度与原抬升高度相差不超过 0.017 mm；特征点及返回点都有实测
到位证据，结束后停止、释放正常。这不是两种路径的等条件节拍对比，也不证明接触力或
外部测量精度。这些历史运行不能验收当前标准接口迁移。更换机器人、固件、工具或工位后须重新核对。固件倍率字段会交替报告
默认 50 和逐段请求值，因此记录保留原始观测集合，不能把请求值冒充唯一实测倍率。

预览先冻结相机特征及其原始高度，再生成目标高度、CSV 和完整路线。确认后执行；
修改配置、标定版本、模型、起点、设备身份或路线会使预览失效。执行中持续检查绑定、
页面心跳和设备状态。停止不等待视觉处理；异常保持并确认停止与释放，中断记录需核对后重建预览。
结果保留原始特征位置、目标位置、测量位置、逐段实际反馈和末段证据。
异常收尾另存 `stopped-sequence.json`，保留驱动的完整终结观测前缀与最终实测停点；
不将故障后读取的观测补计为验证成功。原动作终态缺失或实例变化时不确认停止。
位置到位记录不等同于力传感或物理接触测量。

执行前重新采图只核对已确认的点集和板位，不重新规划路线。识别到额外特征点时，
它们不加入本次动作；已确认点缺失、身份重复、几何不符或板位变化超过原有 0.5 mm
范围时拒绝执行。控制器仍须重新预检冻结的完整路线、速度、加速度和 CP，并与预览
逐项匹配。执行前的 `plan.json` 保存新观测，`reviewed_plan_sha256` 指明其中的
`steps` 来自哪份已确认计划；实际执行证据另保存完整 `reviewed-plan.json`。

运动返回与整体验证分别记录。全部路径有实测终点且控制器确认返回成功后，
`motion_completed=true`；若后续相机监视或停止收尾失败，页面显示“运动完成，
后续检查失败”，整体仍为失败，不能继续执行或自动清除中断记录。仅点数达到
总数不代表已返回。观测故障保存首次来源、时间、阶段及最近总览帧序号和年龄；
停止边界之后才结束的图像读取不再产生新故障，也不能覆盖此前的失败。
运行中的图像过期、控制权与机器人反馈检查保持不变。

## 机器人适配边界

共用 `geometry.cartesian_route` 输入基座位置、完整 xyzw 四元数和视觉特征，
输出恒姿态笛卡尔段，不假定关节数量。SDK、逆解、可达性和厂商发令属于外部控制器。
默认 `moveit_sequence` 后端读取所选机器人的能力，使用同一套官方 MoveIt 消息。
M1 和 Piper 提供驱动侧实现；不支持能力会明确拒绝，不静默切换机器人或降级路径。
Piper 百分比基于 URDF/规划配置，M1 基于固件 SpeedL/AccL；不能当作同一物理速度。
模型、有效 TCP/相机标定和安装 frame 必须与所选设备一致。
逐段实测和设备元数据仍是项目只读 ROS 扩展，生产者心跳也是附加契约，详见
[标准序列接口](../moveit-sequences.md)。仅具备 stock MoveIt action 的驱动需要补齐
这些观测/生命周期能力，不能宣称任意机器人无需驱动适配即可执行。

定位相机和监视相机由页面选择，总览 ROS 相机可通过 `overview_camera` 配置；通用后端
不打开 USB 设备。旧 `m1pro` 后端仍保留，供旧入口和中断记录核对，它不是默认迁移路径。

其他驱动通过 Python entry point 组 `robot_calibration_ros.tcp_verification` 注册适配器，
配置 `adapter` 选择名称。工厂接收 `FileSource`，实现 `backend.Backend`：

| 接口 | 必须提供的语义 |
| --- | --- |
| `active` / `viewer` / `inspect_rates` | 只读标定版本、动态设备/图像/模型、真实控制器能力 |
| `preview(data, job)` | 无运动的 `Preview`，校验标定、起点、设备身份、完整路径、工具与实际控制器范围 |
| `execute(data, preview, job)` | 重新核对封存预览，独占执行、逐段检查、停止保持与释放；不能将演练作为硬件成功 |
| `acknowledge(data, sha, job)` | 核对中断记录和实际停止释放，仅确认记录，不隐式重启运动 |

`job.check()` 必须覆盖预检与执行，`job.attach(run)` 将取消连接到执行器的 `abort`。
执行器需暴露 `phase/index/rows`；通用执行器的 `rate_feedback` 提供声明的标签、单位、
来源、样本数及实测值集合。旧适配器的 `speed_l/acc_l` 仅作兼容读取。
行记录提供 `index/nominal_m/measured_tcp_m`。
硬件完成结果必须包含匹配的 `plan_sha256`、`status=completed`、`position_verified=true`、
完整 `completed` 记录以及 `stop_confirmed=true`。不支持的适配器直接拒绝，不回退演练。
新适配器需自行完成控制权、互锁、终止、恢复、实际单位和实机验收。

旧工位入口可以传入自定义 source，解析本站依赖清单、ROS 相机标识和模型资源；
本站仅保留这些配置职责。旧 CLI 使用相同适配器库、相同锁标识与中断文件，防止双入口并发。

## 软件验证

`tests/tcp_verification` 覆盖通用几何、配置/绑定拒绝、独立依赖边界、阶段倍率、
M1 反馈和 UI 状态。浏览器测试需已构建并 source ROS，选择空闲隔离域：

```bash
ROS_DOMAIN_ID=208 ROS_LOCALHOST_ONLY=1 ROBOT_TEST_ROS=1 ROBOT_TEST_BROWSER=1 \
  python -m pytest tests/tcp_verification/test_dashboard_ros.py -q
```

该测试主动屏蔽 `station_runtime`、本站包和 `dobot_control`，验证安装后的通用节点
可独立提供页面、ROS 状态、取消与断线停止。M1 发令回归使用隔离模拟固件，不能作为实机验收。

## 错误显示

预检和执行失败显示对应请求的控制器原因、错误名称及来源，保留原始代码供诊断。
M1 关节命令越界包含路径段、目标坐标、关节实际要求值和允许范围。
状态检查列出实际失效项及状态年龄；网络、相机、3D 更新和心跳错误分别显示其来源。
如果外部控制器只返回标准数值而未提供详细诊断，页面明确说明缺少详情，不把猜测作为原因。
诊断补充契约见 [标准路径接口](../moveit-sequences.md)。

执行结束可能早于最后一条页面心跳的返回。心跳被拒绝时，页面先读取同一预览摘要的最新状态：
已完成且停止确认的任务保留成功结果，失败或停止中的任务显示其真实状态。仍在执行、
终态不可读、停止未确认或摘要不匹配时继续报错；旧响应不能清除新执行的所有者。
这只处理页面收尾，不延长控制器心跳期限，也不自动重发运动。

结束后的视觉复核先确认原动作成功、实际返回及停止释放，再采集来源时间晚于该确认时刻的
五帧图像。仅当组内位姿不稳定时继续采集下一组，整个过程最多 3 秒、5 组，并响应停止；
第一组稳定观测立即按原 0.5 mm 判据与执行前板位比较，帧间判据同样保持不变。
运行目录保存各组 `completion-{组号}-top-{帧号}.png`、`completion-check.json`，以及求解成功后的
`completion-board.json`。失败记录区分采图、多帧稳定性和板位比较阶段；稳定的越界板位
不会通过自动重采被改写为成功。原失败轮次保留，恢复只核对停止和释放。
