# Dobot M1 Pro：手眼、固定针尖 TCP 与重建

沿用[相机标定节点](ros-calibration.md)的设备发现、会话和报告目录。M1 Pro 使用共享命令；
设备声明的 `presentation.package` 为 `dobot_control` 或 `information.kinematics` 为
`m1pro_scara` 时，视觉控制台只观察。用机器人自己的控制台完成定位和停止。
相机采图前退出拖动并停稳。反馈须有固定的控制器实例、命令代次、坐标快照和关节身份。
第三轴速度单位是 m/s。四轴的工具姿态只允许绕 Z 旋转。

## 眼在手上

选择「SCARA · 眼在手上」，填写与原图分辨率相符的固定内参、畸变，以及标定板
坐标原点在机器人基座系下的有符号 Z（网页 mm，JSON 为 m）。低于基座零面取负值。
以下仅为仿真示例，同一对象可作为 `create` 和
`CameraCalibration.run` 的 `scara` 参数：

```json
{
  "image_size": [960, 720],
  "camera_matrix": [[680, 0, 479.5], [0, 680, 359.5], [0, 0, 1]],
  "distortion_coefficients": [0, 0, 0, 0, 0],
  "board_z": -0.042,
  "datum_source": "synthetic board origin in robot base",
  "estimated": true
}
```

保持板不动，改变 XY 和腕角，至少三个有效拟合姿态。只有绕单点旋转、只升降、
只有平移或腕角变化不足都会失败。优先使用有唯一角点身份的板。手动采图时预先指定
拟合或验证；SCARA 的验证图不进入拟合。没有指定验证图时只报告拟合结果。
固定内参不重新拟合、不出内参报告。手眼报告和 JSON 保留基准与估计标志。
仅固定板原点 Z，板的 XY、姿态与相机到 TCP 的完整变换均参与求解。旧会话的
`camera_z_m` 是另一种约束，仍可按原定义求解；不能与 `board_z` 同时提供。

```python
from robot_calibration import CameraCalibration

result = CameraCalibration(toolkit_root, pattern).run(
    views, new_output, mode="scara_eye_in_hand", scara=params, minimum_fit_views=3,
)
```

相机→基座 = 实测 TCP→基座 × 相机→采图 TCP。换 TCP 后不能沿用旧坐标链。
绝对 Z 不可由腕角观测验证。单张图配外部完整板位姿的估计仅在
[工具库](../../third_party/camera_calibration_toolkit/docs/scara_eye_in_hand.md)提供。

## TCP

通用多轴对针使用 `robot_application_toolkit.tool_geometry.fit_pivot`，无需安装 Dobot 驱动。
M1 Pro 的原生停稳检查和 SCARA 求解另需匹配的 `dobot_control` 及其机器人应用工具库；
部署时用节点的 Python 验证 `from dobot_control.calibration import CalibrationSession`
和 `from dobot_control.frames import FrameModel` 均可导入。只安装通用工具库并不提供这两项设备能力。
在固定针尖节点选择 SCARA，
填写针尖在**机器人基座**下的高度（网页 mm）和来源。
API `/api/tcp/create` 额外接收
`"scara":{"reference_z_m":0.025,"height_source":"synthetic fixture"}`（m）。
从反馈和配置工具恢复裸法兰。调用 M1 Pro 的对针求解器，以至少三个分散腕角求 XY；
工具 Z = 针尖 Z − 拟合法兰 Z 均值。角度按总法兰偏航计算，拟合和验证样本间隔至少 2°。
求解后再取三个新姿态独立验证。保留原工具方向，报告每点误差、RMS 和最大误差；
不自动选用或安装候选。

## 三维重建

可在[扫描节点](reconstruction-service.md)逐点采集，或从同机器人、相机、坐标的
标定会话导入图像。支持的 OpenCV 畸变模型会连同固定内参、SCARA 参数和手眼矩阵
传递到计算端。SfM 仍只使用图像估计几何。带 SCARA 标定的计算结果另含
`trajectory`：以图像摘要配对已注册视角，用拟合组相机中心估计 SfM 到基座的
相似变换，分别报告拟合和验证 RMS（m）。未注册视角不计入；拟合视角不足或共线时
返回不可比较状态。轨迹验证组不参与相似变换拟合，但可能参与 SfM；
Gaussian 渲染留出集另行划分。尺度、覆盖和实体精度均需另验。
