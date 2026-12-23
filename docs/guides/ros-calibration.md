# ROS 相机标定节点

`robot_calibration_ros/camera_calibration_node` 将设备发现、标定会话、采图和原生报告组织为
独立 ROS 2 节点，并提供本地 Dashboard。它不依赖工位源码、配置清单或工作目录。
算法仍是 `robot_calibration.CameraCalibration` 调用 `camera_calibration_toolkit` 的公开 API；
离线 Python 用法不依赖 ROS。机器人示教使用 `robot_application_toolkit` 的现有租约
控制接口，节点不包含机器人驱动、运动学或工位专用路径。

M1 Pro 等四轴场景请参阅 [SCARA 手眼、TCP 和重建](scara.md)。SCARA 手眼使用外部
高度和固定内参，保留独立验证组；M1 Pro 使用只读采图，不走下述租约示教和重采。

## 安装和启动

初始化本仓库直接管理的 `camera_calibration_toolkit` 子模块，安装 `robot-calibration`，
安装 `robot-calibration-ros`，以及工具库的 `robot_runtime_common`、`robot_status_redis`、`robot_application_toolkit`。
在 ROS Humble 工作空间构建 `industry_cv_interfaces` 和 `robot_calibration_ros` 后 source setup。
示教还需要工具库的 `robot_application_interfaces`。机器人三维网格及 Three.js/URDFLoader
从设备声明指定的已安装控制器包读取，不复制模型或依赖源码。

```bash
ros2 launch robot_calibration_ros calibration.launch.py \
  station_id:=workstation mode:=sim \
  toolkit_root:=/path/to/camera_calibration_toolkit \
  data_dir:=/path/to/local/calibration-data \
  dashboard_port:=8097
```

浏览器打开 `http://127.0.0.1:8097/`。如果标定依赖安装在虚拟环境中，另传
`python:=/path/to/venv/bin/python`。`dashboard_port:=0` 只提供 ROS 接口。
`pattern_file:=/path/to/board.json` 设置默认板；缺省为 8×6 内角点、20 mm 格长的
普通棋盘格。界面允许创建会话前修改参数，必须与实物一致。
所有输出写入显式 `data_dir` 下的 `sim/` 或 `hardware/`，不写安装目录。

节点只连接已有 ROS 设备，不启动、使能或移动机器人；真实设备使用显式
`mode:=hardware`，并沿用现场 ROS domain。测试应使用独立 domain 和 `mode:=sim`。

## 设备接入

节点通过 `/<station_id>/devices` 的版本化 `std_msgs/String` 设备目录动态发现全部
已声明相机和机器人，不固定数量、IP 或型号。目录 QoS 为 reliable/transient-local；
过期声明、重复实例冲突和模式不匹配均不作为在线设备。
通用声明实现位于 `robot_runtime_common.devices` / `robot_runtime_common.ros_devices`。

相机声明提供 `sensor_msgs/Image` 原图 topic 和含 `ready`、`mode` 的 JSON health topic。
当前采样支持 BGR8，并检查源时间递增、双时钟帧龄及图像布局。原生相机节点可配置
`discovery_station_id` 和唯一的 `camera_name` 自行声明；若工位已用声明适配器，不要
再为同一设备启用第二个声明者。未设置 `discovery_station_id` 保留原有相机行为。

机器人声明提供统一 JSON state topic；有控制服务时可使用页面示教，没有服务时
保持只读，也能将新鲜、静止的实测位姿用于手眼采样。`presentation.package` 指向
已安装的控制器 Python 包，读取其中 `assets/model` 和 `web/vendor` 展示机械臂。
三维显示优先订阅状态话题同一命名空间下的 `robot_description`（`std_msgs/msg/String`，
建议 transient local），也可用设备声明 `topics.robot_description.name` 指定话题。
描述变更只重载该机器人的可视模型；网格由本机控制器或已安装 ROS 包提供。
未发布描述时使用本地 URDF。若包内有多个 URDF 且文件名与末端类型不一致，在设备声明的 `presentation.model_file`
显式指定相对 `assets/model` 的文件名，例如 `nero.urdf`；指定文件缺失或越界时拒绝加载，
不猜选另一个模型。切换机械臂会切换三维观察的基座，未知基座关系仍不猜测定位。
没有模型时仍显示关节/TCP 状态，明确提示模型不可用。
单独发布任意图像 topic 而未声明设备和健康信息，不会被静默当成已验证的标定来源。

## 实时显示与静止采样

切换相机选择器立即预览，无需先创建会话；不同页面可以独立查看不同相机。
浏览器以最高 30 Hz 请求 `/api/calibration/cameras/<camera_id>/live` 与
`/api/calibration/cameras/<camera_id>/preview.jpg`，从 ROS 按需订阅并缓存相应相机。
未被查看的额外订阅在 5 秒后释放；原 `/api/calibration/live` 和
`/api/calibration/preview.jpg` 保留为当前采集会话的接口。
图像显示不等待完整会话、报告或角点检测。预览只使用最新帧，
最多缩放到 1280 像素宽；USB/网络相机的实际帧率仍由图像源决定。原分辨率图像用于
检测与样本保存。角点检测独立运行，页面显示检测状态，并可通过“查看角点标注”
打开对应的检测图；不把旧帧角点叠加到正在移动的新帧上。
机器人反馈单独以最高 50 Hz 读取，三维关节、TCP 及相机坐标链跟随实时反馈。
完整会话/报告列表每秒更新。预览先在后台解码成功，再替换显示图像。临时请求失败
不清空画面；超过 0.5 秒没有成功显示新帧时保留并淡化上一帧，明确显示“上次画面”，
并禁用采集。切换相机或会话则清除旧画面，拒绝旧请求在新选择中完成绘制。
完整会话查询失败不会干扰仍在正常更新的视频。采样时效和运动保护独立执行。
已有会话及样本继续绑定创建时的相机。当前预览与会话相机不一致时禁用采集并提示
创建/打开对应会话；角点状态及标注也不跨相机显示。采集请求携带 `camera_id` 和
`session_id`，后端再次验证身份，避免切换期间把原相机样本当作新相机采集。

物理按钮示教退出后的 `physical_teach_released` 状态可以只读采样：必须明确报告
`physical_teach.active=false`、`pending=true`、`command_ready=false`。采样不恢复
控制、不使能、不申请租约。仍要求反馈帧龄小于 0.2 秒、关节速度不超过 0.02 rad/s，
并在半秒观察窗内连续核对位姿、坐标配置、控制权和物理示教代次；活动拖动、运动、
陈旧反馈或姿态变化都拒绝保存。采样按钮显示当前就绪原因，最终保存时再次验证。

## 两种采样流程

### 示教后自动手眼标定

Dashboard 按“选择设备 → 示教与选点 → 自动运动采集 → 报告与坐标”组织：

1. 选择机械臂、相机、板参数和安装批次，创建手眼会话。
2. 使用机械臂自己的物理示教方式，或控制器页面/本页提供的示教工具。
   “记录当前点位”保存静止时的实测关节和 TCP；“开始录制轨迹”以最高 20 Hz
   读取实测反馈，结束后按指定数量均匀选点。录制本身不申请控制权、不发送运动。
3. 连续路径按位移和姿态变化构成的累计路程选取实际记录，1 rad 旋转按 0.1 m
   计入路程，停留不增加长度，不插入虚构位姿。相似点、过短路径和中断记录拒绝执行。
   默认 36 点，每第 6 点保留验证用途标签（控制台求解仍使用全部图像）；蓝线显示示教路径，编号圆点及小坐标轴显示
   采样位姿，独立验证点用绿色表示。离散点保留记录顺序。
4. 结束拖动，查看计划并核对点间运动路径。点击“开始自动采集并标定”后显式申请
   控制权、使能，机器人依次执行有时长的关节运动。运动规划、到位判断与控制由
   机器人侧承担；现有 ros2_control 机器人通过标准 `FollowJointTrajectory` 执行。
   标定节点监视控制权、坐标、实测 TCP 范围和运动终态，不自行流式发送关节目标。
   静止观测计划保留拖动记录，执行目标距关节限位至少 0.1 rad，单轴调整最多
   0.15 rad；要求机器人声明 `per_motion_joint_tolerance`，本次到位范围为 0.08 rad。
   该范围经标准动作的 `goal_tolerance` 传递，不修改后续运动的默认精度。限位调整
   后的目标和点间关节路径通过 URDF FK 计算；先与全部示教反馈核对，再加入 TCP
   观察范围。模型哈希、调整量和实际采图位置均保留。
5. 每点运动成功且状态话题确认 idle 后，在同一 JTC 中保持当时的实测关节位置，并保留控制租约
   及保持目标证据；连续观察静止，再按原时效、速度和位姿门槛采图。采样观察期间若
   又检测到微动，仅丢弃未提交的观测，在限定时间内继续等待静止。15 秒仍不稳定时，
   最多两次以新的实测关节位置建立保持，再重新验证完整静止窗口；每次新保持的目标、
   运动身份和原因写入记录，不重新发送原示教目标或结果未知的命令。
   运动失败、控制权变化、相机实例变化、故障或数据写入失败仍中断并保留部分记录。
6. 全部图像保存到新的采集会话，原示教及失败记录保留；释放机器人控制后自动求解。
   完成后可打开原生内参/手眼报告，并在统一三维场景中查看相机和标定板坐标。

控制台将当前会话的全部原图送入求解，不以计划数量、30/6 配额、原用途划分或
采集时的 `calibration_usable` 标记拦截。`calibration_readiness` 保留原图数量和
采集预检统计，`policy=all_captured_images`，`ready` 仅表示已有原图、可以发起求解；
不表示角点检测或数值求解已经通过。空会话不能求解。

`CameraCalibration.run(..., use_all_views=True, minimum_fit_views=None)` 让工具库重新
检测全部原图并过滤无角点图像，保留算法本身的最低检测数量及数值校验。默认 API
仍保留原来的拟合／验证分离行为；控制台显式使用全图模式。结果记录 `source_splits`、
`detected_fit_ids`、`not_detected_ids`，`independent_validation=false`；原用途标签
不被改写，也不把本次拟合图当作独立验证。`acquisition_summary.capture_warnings`
保留采集预检失败记录，`excluded` 只列实际求解未检出的图像。

采图和控制收尾完成后若求解失败，示教状态仍为 `captured`，记录
`automatic_calibration_failed`，任务本身仍失败。打开会话时采样数量显示已有点位数；
查看或生成计划不会重新选点。点击“按完整轨迹重新均匀选点”会替换现有点位，
也可能选中板不可见的位置；计划采样数量不是求解门槛。

部署新的实例运动学模型后，可在新会话的 `import_teaching` 请求中显式指定
`reproject_model: true`。仅模型哈希变化且工具、参考坐标、修订和关节身份均一致时
允许导入；保留原始关节、时间、旧位姿和源文件哈希，以当前 URDF FK 重算显示位姿。
旧采样点和执行计划清空，必须重新选点、预览并生成计划。它不是新采集，不自动运动。
连续轨迹的 `sample_teaching` 也可传 `recorded_indices`，按严格递增的原记录序号选取
2–300 个点，与 `count` 互斥。可据旧图像的板可见性选择新一轮观测位置；关节测量
不会插值或改写，拟合/验证划分仍在新图像采集前冻结。

选点后点击第 2 步的“下一步：查看示教采集计划”，会进入第 3 步并生成计划。
核对计划后勾选执行确认，再点击“开始自动采集并标定”；按钮下方显示未满足条件、
申请控制权、使能、执行进度或失败原因。计划 120 秒过期，或刷新页面后，点击
“生成 / 更新示教采集计划”即可重新核对当前起点，已有轨迹和采样点不会丢失。
如果上次停止、失联或控制权中断留下锁存故障，启动按钮禁用并在旁边显示原因及
“核对现场后解除中断”。检查机器人已静止、没有其他控制者后显式恢复，再更新计划
并确认启动。恢复本身不使能、不申请控制权或续跑；机器人实际故障仍须先处理。
下方“重新拍摄已有图像的记录位姿”是补充工具，使用已有图像的位姿及自己的重采
计划，不执行新录制的示教点。缺少对应重采计划、确认或控制权时该入口禁用。

示教数据独立保存在会话的 `teaching.json`，连续录制每秒持久化一次，最长 10 分钟。
页面重开或进程重启不会续录/续跑；重新记录会归档原文件。自动采集保留源示教点、
源时间、目标关节、运动身份、实际图像和前后实测位姿。三维蓝线是示教实测路径，
不是机器人规划轨迹或碰撞检查结果；点间关节运动仍需在执行前核对。

允许物理示教已经松开、硬件明确报告未 armed/claimed 的机器人被动申请控制权及
解除控制台中断；真正恢复驱动仍需单独的显式使能。活动示教按钮不会被接管。

运动的标准执行接口是
`/<robot_namespace>/joint_trajectory_controller/follow_joint_trajectory`
（`control_msgs/action/FollowJointTrajectory`），支持关节轨迹、反馈、终态与取消。
当前标定节点通过 `RosRobotClient` 调用机器人应用层的 ROS 控制事务；机器人侧再
调用该标准 Action。它没有直接持有 JTC 的 ActionClient，也不使用旧 `/command/*`
主题。上层保留控制权、使能、互锁与停止收尾；TCP 目标的运动学转换同样由机器人侧
处理。JTC 本身不提供统一的笛卡尔位姿、物理拖动或相机采集接口。

**固定相机内参**：选择“固定相机内参 · 手动移动棋盘格”。无需选择或连接机器人。
保持相机、镜头和分辨率不变，移动并倾斜棋盘格，覆盖不同位置、距离和方向；每次
停稳后点击采集。图像有独立来源与检测记录，机器人位姿和手眼矩阵为空，不生成假位姿。
此模式不执行机器人重采；完成的是相机内参，不是相机在机器人基座中的外参。

**末端相机内参和手眼**：选择“眼在手上”，将相机固定在机器人末端、棋盘格固定在
工作区。可用机器人控制台移动，也可显式申请本页示教控制权后使能，进行关节点动、
能力允许的零力拖动或 SpaceMouse 示教。结束运动、实测静止后采集图像与 TCP→base。
页面同时展示机器人实测姿态、相机原图及角点。已记录位姿可经显式工作区/路径确认
后重采，每次产生新会话，保留原始数据。

另保留“眼在手外”：固定相机观察刚性安装在机器人末端的板，使用机器人位姿求解
外参；手持移动的棋盘格不能用于这一模式。

控制台使用会话中的全部原图，由算法过滤未检出角点的图像。机器人坐标配置、板身份和成像
分辨率不能混用，重复图像和不足的手眼位姿变化会被拒绝。采图时间是主机接收时间，
不声称硬件曝光同步。求解在独立、可取消子进程中进行，观察和停止服务保持响应。

报告页直接打开工具库生成的内参/手眼 HTML 和图片。结果保留 `accepted=false`，
不自动安装机器人坐标或将拟合误差当成 TCP 实物精度验收。

## ROS 接口

| 接口 | 类型 | 用途 |
|---|---|---|
| `/camera_calibration/status` | `std_msgs/String` | 服务实例、设备、当前会话、观测和任务进度 |
| `/camera_calibration/command` | `industry_cv_interfaces/srv/CalibrationCommand` | 会话、采图、示教、重采与求解事务 |
| `/camera_calibration/cancel` | `std_srvs/Trigger` | 请求取消当前工作并停止本节点持有的示教会话 |
| `/<station_id>/calibration/observation` | `std_msgs/String` | 带源时间的板观测，不授予运动 |

先以 `schema_version=1, operation=state` 读取状态和响应的 `server_instance`。写请求
必须绑定该实例，提供唯一 `request_id`、未来 30 秒以内的 `deadline_unix` 和
JSON 对象 `payload_json`。操作名与 Dashboard 相同：`create`、`select`、`capture`、
`solve`、`preview_replay`、`replay`、`acquire`、`teach`、`heartbeat`、`stop`、`recover`、
`spacemouse`。采样/求解返回任务 ID，需观察终态；重复事务 ID 返回既有提交结果，
不同内容复用 ID 被拒绝。重启后必须重新读取实例、核对旧任务，不能自动续跑。

示教工作流另提供 `record_point`、`record_start`、`record_stop`、`record_clear`、
`sample_teaching`、`plan_teaching`、`run_teaching`，都需携带当前 `session_id`、
`robot_id`、`camera_id`。均匀选点增加 `count`（2–300）；执行增加 `session_key`、
`setup_confirmed=true`，默认 `solve=true`。`solve=false` 仅采图，不伪装成完整标定。
执行计划绑定示教版本、坐标和起点，120 秒过期。`state.teaching` 返回录制状态、
记录数量、显示路径和采样点；`state.job` 的 `phase/progress/total/target_session`
用于显示逐点执行、等待、采图和求解进度。停止保留已完成样本，不自动重试运动。

创建固定相机会话的 payload 示例：

```json
{
  "camera_id": "fixed_camera",
  "calibration_mode": "intrinsic",
  "board_frame": "board_A",
  "setup_id": "installation_1",
  "pattern": {"pattern_id": "standard_chessboard", "parameters": {"width": 8, "height": 6, "square_size": 0.02}}
}
```

手眼会话增加 `robot_id` 并选择 `eye_in_hand`。采集 payload 为
`{"split":"fit"}` 或 `{"split":"validation"}`；求解 payload 为 `{}`。
示教仍要求独立确认互锁、申请租约、使能及持续心跳，控制器继续实施原有限位和
停止条件。失联、页面离开、外部停止或实例改变均不能自动恢复动作。

独立标定进程在视觉库初始化后、开放命令前使用工具库的 `freeze_startup_heap`，
减少启动对象的循环 GC 遍历；启动对象保留至进程结束，后续对象仍自动回收。
导入或嵌入控制台不改变宿主的 GC 策略。ROS 状态发布只读内存快照，历史会话
查询不持有实时反馈锁，已启动服务的心跳不等待初始化锁；磁盘保存仍必须成功后
才能计入采样进度。心跳 Worker 仅分离前端调度，浏览器整体卡顿仍可能使心跳失效，
原有 1.5 秒心跳、0.2 秒机器人反馈和独立静止采图门槛不变。到位范围仅由本次
静止观测计划明确指定，普通运动继续使用控制器原默认精度。

3D 中黄色板表示求解得到的标定参考，浅蓝色板表示独立实时观测。眼在手上时，
每张检测图像按接收时间匹配机器人历史反馈，在相邻反馈间插值平移和旋转，再
组合该次 TCP、手眼变换和板到相机的检测变换，得到基座坐标下的观测。它不会
随之后的 TCP 更新移动，也不使用参考板位置来强制重合。固定相机的观测直接通过
相机外参换算；纯内参会话保留相机坐标。

`/api/calibration/live`（以及逐相机 live）中的 `scene_observation` 携带会话、相机、
解身份、图像时间、机器人时间区间、固定参考坐标下的变换及过期时间。历史反馈
间隔至多 0.12 秒，最多等待 0.12 秒获取后一条反馈，不外推或跨坐标版本插值。
机器人反馈时刻由本机接收时间减反馈年龄估计；相机仍是主机收图时间，**不是硬件
曝光同步**。这些配对只用于显示，不提高标定精度等级或改变采样/运动门槛。
等待新配对时，前一有效观测仅保留至其原始 0.5 秒期限；丢板、换会话/坐标或过期
会隐藏观测。浏览器按实时响应更新，旧完整状态响应不能倒退观测或重新绑定当前 TCP。

示教路径只记录实测机器人位姿，不代表每个位置都能看见标定板。自动采集会保留
板不可见、角点不足 16 个或板在两帧间位移超过 2 px 的静止原图及机器人实测位置，
设置 `calibration_usable=false` 和 `rejection_reason`，继续拍完整轨迹。这些是采集预检记录，
求解时仍提交全部原图并重新检测；求解摘要分别记录预检与实际过滤结果。单次手工“采集”
仍拒绝不合格板观测。相机失联、机器人移动或控制权变化继续中断，不能作为板缺失跳过。

`import_teaching` 接收当前会话/机器人/相机身份及 `source_session`，将已完成录制
的路径复制到无示教记录的新会话，校验设备、关节和工具坐标，并保存来源哈希。
原文件不修改；随后可调用 `sample_teaching` 调整采样密度。它不取得控制权或运动。

## 验证

预览显示的浏览器回归无需 ROS 或硬件：设置 `ROBOT_TEST_BROWSER=1` 后运行
`ros2/robot_calibration_ros/tests/test_calibration_preview_browser.py`；默认 Chromium，
可设 `CALIBRATION_TEST_BROWSER=firefox` 使用已安装的 Playwright Firefox。
覆盖请求/解码失败、过期标识、会话切换时的旧帧拒绝及图片资源回收。

离线运行 `pytest tests/unit/test_calibration_sessions.py`。隔离 DDS 下运行：

```bash
ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1 ROBOT_TEST_ROS=1 ROBOT_TEST_BROWSER=1 \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest \
  ros2/robot_calibration_ros/tests/test_calibration_dds.py -q
```

此测试从 ROS 接收 36 个独立渲染视角，覆盖无机器人固定相机、末端手眼、设备热加入/
失联、重复事务、旧实例拒绝、原生求解和浏览器报告。渲染图和注入的实测位姿字段
属于光学/传输夹具，不是实机标定验收。示教控制另由工具库和工位的原生仿真测试验证。
