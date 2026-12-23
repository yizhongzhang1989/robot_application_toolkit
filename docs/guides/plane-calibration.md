# 固定相机的工作平面标定

`plane_calibration_node` 将固定相机的图像位置直接映射到机器人基坐标 XY，
另附采样时约定的 TCP 高度和工具朝向。适用于 SCARA 或其它机器人在固定高度、
固定朝向下的定位准备；不需要完整相机外参或手眼标定的多轴旋转激励。
第一版通过用户对点采样，不提供自动网格运动、抓取或旋转物体的朝向标定。

## 启动与边界

安装视觉核心、`robot_calibration_ros` 和 `robot_application_toolkit`，构建并 source ROS
工作空间（包含 `industry_cv_interfaces`、机器人应用接口和公共运行包）：

```bash
ros2 launch robot_calibration_ros plane_calibration.launch.py \
  station_id:=workstation namespace:=/workstation mode:=sim \
  data_dir:=/path/to/site/plane-calibration dashboard_port:=8094
# Python 依赖在虚拟环境时增加 python:=/path/to/venv/bin/python。
```

打开 `http://127.0.0.1:8094`。真实设备须显式设置 `mode:=hardware`，使用与设备
一致的 ROS domain、localhost 配置及 station_id。启动只发现设备；连接时优先读取
声明的元数据，缺少基坐标信息则通过原生 ROS 服务进行一次只读 `info` 查询。
随后关闭查询客户端，长期客户端移除控制服务能力，只订阅反馈。
没有机器人 SDK、运动发布者或运动 RPC。
可设 `dashboard_port:=0` 只运行 ROS 服务。

相机须声明 `image` 与 `health` topic，机器人须声明 `state` 和
`information.base_frame`（也可通过声明的原生服务查询 `info.base_frame`）。
支持任意轴数；静止判断依据实测 TCP 的位置和朝向，
不把 SCARA 直线轴的速度当作角速度。机器人反馈需要有效的 `tcp_pose`、`frames`、
后端、健康与控制权状态，遵循公共机器人反馈协议。

第一版限定相机固定、机器人 reference 与 base 一致，平面平行于基坐标 XY。
保持工具安装、朝向、镜头和工作面不变。图像特征的高度必须与实际定位特征一致：
桌面标定不能直接用于有明显高度的物体顶面。输入已知内参与畸变参数可先去畸变，
否则直接拟合原图，镜头畸变的影响由新位置验证发现。不会自动估计 Z、TCP 偏移、
相机外参或倾斜平面，也不能检测没有软件状态变化的物理安装偏移。

## 页面流程

推荐使用创建会话时默认的“标定板 / 固定标记”模式（`correspondence_mode="fixed_points"`）：

1. 固定相机和标定板，工具移开后“拍摄底图”。可识别编码标记中心、板角点，
   也可点击至少五个可辨认的固定位置（推荐 6–9 个，内部点留作验证）。自动检测
   复用 `CameraCalibration`，启动时通过可选 `toolkit_root`、`pattern_file` 配置；
   也可在页面输入本次板定义。普通无编码棋盘的编号有方向歧义，板安装不能旋转。
2. 核对编号，确认板、标记物与相机保持固定，保存底图。底图有独立 ID、原图哈希
   和来源时间；不是机器人的接触记录。可见标记的板坐标仅是板定义，不直接作为
   机器人坐标。机器人 reference 仍要求为 base。
3. 选择编号，将 TCP 对准同一个物理点，结束拖动，再点击“板未移动且 TCP 已对准，
   记录当前 TCP”。节点重新冻结新鲜实测位姿与当前原图；像素取自底图，吸盘遮挡
   目标时仍可记录。高度留空时，以首个实际对点确定高度与朝向；之后沿同一平面对点。
   明确填写高度时保留创建时的高度与朝向约束。
4. 至少四个不同固定点参与拟合。同一点可重复对准，保留每次实测值，按该点均值
   拟合并显示重复散布；每条原始样本的残差仍须满足阈值，不用均值隐藏异常对点。
5. 用未参与拟合的固定点进行独立验证，通过后启用映射。当前解的验证点不可重复
   使用；重采需先排除旧记录。已有机器人对应记录时不能替换底图，应建立新会话。

采样时会再次识别当前图像中可见的固定点：共同点偏移超过 2 px 时拒绝采样。
至少三个不共线共同点可记录为可见点稳定检查；遮挡或手动标记不足以检查时，
记录为人工固定性确认，不声称视觉已证明板未动。点击记录明确表示操作者确认
TCP 已对准，节点不自动测量接触，也不会控制机器人运动。

需要沿用逐帧自由点选时，创建会话选择 `correspondence_mode="free"`（API 兼容默认值）：

1. 选择固定相机、机器人，点击“连接预览”。将工具放在实际采样高度和朝向，
   创建会话；高度留空表示使用当前实测 TCP Z，输入框和页面显示单位为 mm。
   安装批次用于区分现场相机、镜头、工具和工作面配置。
2. 将工具实际对准平面上的一个可识别点，结束拖动，点击“冻结图像与位姿”。
   在冻结图像上点击实际对准点，保存对应点。图像与位姿在冻结时绑定，之后机器人
   改变位置不会替换该记录的位姿；每个新位置须重新冻结，不能重复使用同一快照。
   工具遮挡目标时需要可见的同心标记或有已知偏移的对准方法，不能猜测遮挡点。
3. 至少采集 4 个不同且不共线的拟合点，推荐覆盖工作区四周和内部。
   “求解平面映射”使用全部启用的拟合点；没有计划采图数量门槛。
   图像上绘制拟合区域，区外投影拒绝。可切换点击用途查看候选坐标。
4. 在求解后的新位置采集“验证”点，计算验证误差，通过后“启用已验证映射”。
   至少一个新位置才可验证，建议内部和边缘多点检查；单点通过只证明该点的误差，
   不代表完整区域精度。已有拟合点不能冒充独立验证。

冻结时要求新鲜机器人反馈、无活动拖动或控制租约，观察至少 0.35 秒，TCP 位置变化
不超过 0.3 mm、角度变化不超过 0.003 rad；标准配置的采样高度偏差上限 1 mm、
朝向偏差上限 0.01 rad。图像要求接收时间新鲜，记录帧序号、连接代次和主机收图时间。
这些是软件反馈一致性检查，主机时间配对不等于曝光硬件同步。

机器人本身误差较大、需要先跑通流程时，创建会话可选择“流程验证”
（`validation_profile: "workflow"`）：采样高度容差 5 mm、朝向容差 0.05 rad，
默认 XY 误差阈值 10 mm。`standard` 保留原默认值；可通过 `max_error_m` 显式设置
XY 阈值。配置创建后与原图、误差一起保留，旧会话不自动改变。
会话、解、验证、启用和投影结果均标注 `validation_profile`，页面明确显示
“流程验证 · 不代表精度验收”。放宽配置不改变冻结静止、设备身份、新鲜度、
独立验证和有效区域要求；通过的流程映射不代表生产定位、接触或拾取精度通过。

新增或排除拟合点使当前解失效；新增或排除验证点撤销启用并要求重新验证。
每次重新求解生成新版本，旧验证点不能直接用于新解。原图与排除记录保留，求解和
验证时校验原图哈希。启用仅表示当前 XY 对应点验证通过，不是拾取、TCP 或运动验收。

## ROS 与 HTTP API

节点名 `plane_calibration`；以下名称相对于节点命名空间：

| 接口 | 类型 | 含义 |
| --- | --- | --- |
| `~/command` | `industry_cv_interfaces/srv/CalibrationCommand` | 与页面相同的操作 |
| `~/status` | `std_msgs/msg/String` | 设备、反馈、当前会话与解身份，`motion_authorized=false` |
| `~/cancel` | `std_srvs/srv/Trigger` | 取消正在等待静止的冻结采样，无机器人停止语义 |

先用 `schema_version=1, operation=state` 读取状态和响应中的 `server_instance`。
其它操作携带该实例、唯一 `request_id`、未来 30 秒以内的 `deadline_unix`，参数放在
`payload_json`。相同请求身份和参数返回原结果，参数冲突拒绝；重启后必须重新读取
实例并核对当前数据。HTTP 使用 `GET /api/plane/state` 和
`POST /api/plane/<operation>`，JSON body 同样要求唯一 `request_id`。

| operation | 主要参数 |
| --- | --- |
| `connect` | `camera_id`, `robot_id`，只连接数据预览 |
| `create` | 设备 ID、`setup_id`、`fixed_camera_confirmed=true`，可选 `name`, `plane_z_m`, `validation_profile`, `max_error_m`, `lens` |
| `detect_reference` | `session_id`, `snapshot_id`, `kind:marker_centers/board_corners`，可选 `pattern`；识别同一冻结底图 |
| `set_reference` | `session_id`, `snapshot_id`, `fixed_confirmed:true`，使用 `use_detection:true` 或 `anchors:[{id,pixel}]` |
| `select` | `id`，打开已有会话并核对来源 |
| `snapshot` | `session_id`，返回快照 ID、原图尺寸、位姿及图像 URL |
| `capture` | `session_id`, `snapshot_id`, 原图坐标 `pixel:[u,v]`, `role:fit/validation` |
| `exclude` | `session_id`, `sample_id` |
| `solve`, `validate`, `activate` | `session_id` |
| `project` | `session_id`, `pixel:[u,v]`；可选 `preview:true` 查看未启用的候选解 |

`create` 可传 `correspondence_mode:fixed_points/free`。固定点 `capture` 使用 `anchor_id`、
`alignment_confirmed:true`、`reference_unchanged_confirmed:true`，不需要客户端再次传像素。

外部视觉流程可显式传 `alignment_source:external_visual_confirmation`，并提供
`alignment_evidence:{method,artifact_sha256,observer_camera_ids}`：说明对准方法、外部
观测报告的 SHA256，以及至少两台不同观察相机。默认仍是 `operator_confirmed`。
这些字段记录调用方确认的来源，节点不会校验外部报告中的物理对准，保存
`verified_by_node:false`；仍要求本次对准/固定性确认以及全部原有采样检查，不授予运动权限。
原图保留当前冻结图，样本另外引用底图的 `reference_id`，记录 `reference_check` 和
`alignment_source:operator_confirmed`；不能把底图拍摄时的机器人位姿当作对点坐标。

`lens` 格式为 `{"camera_matrix":[[...],[...],[...]],"distortion":[...]}`。
`snapshot` 的 `image_url` 是缩放的 JPEG 预览，`image_raw_url` 是同一冻结帧的
原分辨率无损 PNG。自动点选应下载后者；其字节哈希与 `capture` 保存的原图一致，
不能用稍后读取的实时图像代替冻结帧。
所有点选使用原图像素，不是缩放后的网页坐标。默认最大 XY 验证误差为 0.001 m。
外层 API 的位置与误差用米，姿态为 xyzw；内部既有 `PlanarCalibration` 模型和原始
验证报告的 `*_mm` 字段继续使用毫米，不改变原公共 API。

`project` 示例参数：

```json
{"session_id":"<session>","pixel":[640,480]}
```

返回 `position_m:[x,y,z]`, `orientation_xyzw`, `frame_id`, `robot_id`, `camera_id`,
`setup_id`, `solution_id`, `active`, `acquisition_mode`, `motion_authorized:false`。
多台机器人可能都声明 `base_link`，消费者必须同时匹配机器人身份。
设备实例重启后需重新连接或打开会话；数据来源、分辨率、工具、reference 或模型
配置变化时拒绝使用旧会话。映射适用性不能仅由图像尺寸判断。

## 实现位置与扩展

- `robot_calibration.plane_calibration.PlaneSessions`：无 ROS 的会话、证据及解版本管理。
- `robot_calibration.PlanarCalibration`：复用的单应性、有效区域与误差算法。
- `robot_calibration_ros.plane_calibration`：独立节点、只读设备接入、网页和 ROS 操作。
- `profiles/plane_calibration`：随视觉核心 wheel 安装的二维界面。

数据按 `data_dir/<sim|hardware>/<session>/` 分离，含 `session.json`、原始 PNG 和
版本化解 JSON。现场记录不放进公共包。后续自动网格采样可在工位的运动编排层调用
相同 snapshot/capture API；控制权、互锁、停止与恢复在该运动层实现，不需要重做
平面算法。当前没有图像目标检测或自动拾取执行器。

有纹理的工具标记可以用 `industry_cv.track_patch_scale_translation` 自动跟踪。
它在有界搜索范围内估计尺寸变化与平移，返回 `scale_xy`、`translation_px`、相关
分数、不同位置的峰值差及边界标记；对应像素为
`scale_xy * reference_pixel + translation_px`。调用方须校验跟踪置信度、设备来源、
固定高度与姿态，并独立确认标记对应的物理点；该函数自身不证明 TCP 或接触。
