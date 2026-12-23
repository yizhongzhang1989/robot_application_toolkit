# 独立重建计算服务

`industry-cv-compute` 提供独立 HTTP 批处理服务，调用本库的 SfM、Brush Gaussian
训练和留出渲染评估。不导入 ROS，不连接相机或机器人；采集方通过数据包上传原图，
计算端不需要访问工位文件路径。`robot_calibration_ros` 另提供独立的重建节点和 Dashboard，
复用通用控制权、示教与静止采图；它们不依赖正在运行的标定节点。

## 本地采集节点

构建 ROS 包后，安装 `robot_calibration_ros` 的 Python 依赖并启动：

```bash
ros2 launch robot_calibration_ros reconstruction.launch.py \
  station_id:=workstation mode:=sim dashboard_port:=8096 \
  data_dir:=./scan-records compute_url:=http://127.0.0.1:8095
```

`station_id`、ROS domain 和 localhost 配置必须与设备声明一致，节点不修改调用方的
DDS 设置。`python` 可指定含依赖的解释器。`calibration_data_dir` 可选指向已有标定
会话根目录，按 sim/hardware 隔离，只读导入同一机器人、相机和工具坐标的原始路径
或图像。导入校验图像哈希，保留原时间、实测关节和来源，不冒充新采集；有同会话
标定解时记录内参及候选状态，并转换 OpenCV/COLMAP 像素中心。

页面支持设备和会话选择、多相机动态切换、URDF 实测关节显示、拖动路径
录制、选点、限位调整预览、静止采图、计算进度与模型查看。设备数量不写死。采图
不要求标定板可见；连续 0.5 秒核对新鲜反馈、静止、控制身份、物理拖动代次和坐标，
确认图像连接未变后保存原图。运动通过共享标准 JTC 接口；轨迹完成后保持当时的
实测关节位置，再独立确认静止。打开页面、创建/导入
会话或启动节点均不使能机器人。

ROS 服务为 `~/command`（`industry_cv_interfaces/srv/ReconstructionCommand`）和
`~/cancel`（Trigger），状态在 `~/status`。命令先读取 `state` 获取 `server_instance`；
写请求绑定该身份、唯一 `request_id` 和未来 30 秒内的截止时间。HTTP 在
`/api/reconstruction/` 下提供相同操作：`create/select`、`record_start/record_stop`、
`record_point/sample_teaching/plan_teaching/run_teaching`、`capture/reconstruct`、
`import_teaching/import_dataset`、`refresh_compute` 及通用控制权/停止操作。
停止会中止本次采集，并对已知计算任务请求取消；以任务终态确认完成。

计算提交前固化数据包及任务身份。通信中断或节点重启后，用“查询已有计算任务”
查询该身份，既不重放运动，也不重新提交训练。相同会话可显式再次训练，旧请求事件、
数据包和模型仍保留。`compute_url` 控制本地或远程服务，结果通过 HTTP 下载并验证
哈希。`viewer_assets` 可指定含 `three.module.js` 和
`gaussian-splats-3d.module.js` 的部署资源目录，成功后生成独立交互查看页；没有资源
时仍可下载 PLY，不隐式联网下载脚本。

## 计算服务

安装 `industry-cv[reconstruction]`，另行准备 Brush 可执行文件和相应 GPU 驱动：

```bash
industry-cv-compute --host 127.0.0.1 --port 8095 \
  --data-dir ./compute-jobs --brush /path/to/brush_app
```

默认仅监听本机。远程部署时由部署方提供受控网络入口，服务本身尚无认证或 TLS；
调用方使用 `ComputeClient(base_url)` 指定 HTTP/HTTPS 地址。服务器拥有训练器路径，
请求只允许有界训练参数，不能提交 shell 命令。服务启动不启动机器人或自动采图。

| 接口 | 含义 |
| --- | --- |
| `GET /health` | 服务身份和可请求状态，不代表训练质量或 GPU 已验收 |
| `POST /v1/jobs?request_id=ID` | `application/zip` 数据包，返回持久任务 ID |
| `GET /v1/jobs/job_ID` | 查询队列、执行阶段、终态及结果 |
| `POST /v1/jobs/job_ID/cancel` | 取消排队任务或请求结束本服务拥有的计算进程 |
| `GET /v1/jobs/job_ID/artifacts/PATH` | 下载本任务目录内允许类型的产物 |

Python 入口为 `industry_cv.reconstruction.client.ComputeClient` 和
`package_dataset(images, destination, provenance=..., intrinsics=None, training=None)`。
打包函数生成 `manifest.json` 与平铺原图，保存文件 SHA-256。服务要求 8–1000 张
内容不同的 PNG/JPEG，总包及解包内容各不超过 2 GiB，拒绝路径越界、重复文件、
哈希不匹配和清单之外的文件。`provenance` 由采集方提供，保存相机、实测关节、
模型及标定来源；当前 SfM 仍从图像求位姿，不将这些来源直接作为几何真值。

训练参数为 `steps`（100–30000，默认 3000）、`max_resolution`（256–1600，默认
1024）、`max_splats`（1000–1000000，默认 300000）和 `eval_split_every`（3–10，
默认 6）。可选 `intrinsics` 包含 COLMAP 相机 `model` 与对应 `params`，传入后
SfM 不再优化内参；参数顺序和像素中心必须与该模型一致。

客户端不自动重试。超时后按 `job_` 加原请求 ID 查询；再次提交必须复用原数据包的
相同字节，不能重新打包后沿用同一请求 ID。相同 ID 和字节返回原任务，字节变化
会拒绝。服务一次运行一个任务，正常关闭会结束自有工作进程；重启时把未完成记录
标为 `interrupted`，不会重新排队。

成功结果包括 PLY 路径和哈希、Gaussian 数量、注册/未注册视图及留出图像指标。
`succeeded` 表示计算完成且评估文件齐全，不是重建质量通过；
`metric_scale_verified`、`coverage_verified` 和评估中的 `quality_accepted` 仍为
false。节点已提供交互查看；板附近区域裁剪、尺度校准与独立物理验证仍需另外完成。
