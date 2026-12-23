# 原生标定与顺序角点

先执行 `git submodule update --init --recursive` 和 `pip install -e third_party/industry_cv -e ros2/robot_calibration`。
本例按 camera_calibration_toolkit README 的 `calibrate()` →
`generate_calibration_report()` 顺序调用，同一个标定对象直接生成原生 HTML。
库不连接机器人，不选择现场轨迹。人工采图和 Agent 采图使用相同输入。

`CameraCalibration.observe(image)` 返回 `corner_indices`（完整板定义中的序号）、
`object_points_m`、`image_points` 和板配置摘要，适用于部分板、乱序检测和连续采图。
它不把图像索引当成新的物理角点身份。

调用方在自己的数据目录建立清单：

```json
{
  "mode": "eye_in_hand",
  "pattern": {"pattern_id": "standard_chessboard", "parameters": {
    "width": 11, "height": 8, "square_size": 0.02
  }},
  "views": [
    {"id": "view001", "image": "images/001.png", "split": "fit", "end_to_base": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]}
  ]
}
```

上述一条记录只演示格式：至少提供 10 幅不同拟合图和独立验证图，覆盖不同旋转、
距离和画面位置；手眼使用每幅图采集时的实测末端到基座矩阵（m），不要填运动指令。
`intrinsic` 不需要位姿；`eye_in_hand` 对应腕部相机与固定板；`eye_to_hand` 对应固定相机
与安装在机器人上的板。当前固定板的固定相机不能使用后一模式猜测手眼关系。
路径相对于清单。板参数遵循工具库保存的原生 JSON。

```bash
python examples/calibration/run.py --toolkit-root third_party/camera_calibration_toolkit \
  --manifest /path/to/capture/manifest.json --output /path/to/new-result
```

直接打开 `intrinsics/calibration_report.html` 和 `handeye/calibration_report.html`。
本站式流程状态和独立验证残差另存 `workflow.json`；不改写工具库页面。
低重投影误差不证明 TCP、接触或机器人绝对定位精度，人工验收由调用项目保存。

每次计算另存 `input.json`，保留输入图像、实测位姿和拟合/验证划分。工作流的
`reports[label].json` 指向原生工具库 JSON；重新输出保存状态的报告可调用：

```python
from robot_calibration import restore_calibration_report

restore_calibration_report(
    toolkit_root, native_json_file, new_output_directory, mode="eye_in_hand"
)
```

该调用校验保存状态往返及图像身份，直接调用工具库生成 HTML。需要重新拟合时，
以 `input.json` 作为示例脚本的输入再次运行；它会从同一标定对象计算并生成报告。

`CameraCalibration.ordered_corners()` 返回工具库 `generate_object_points()` 的全部角点顺序；
传入 `board_to_frame` 与明确的 `frame` 可得到目标坐标。普通棋盘、ChArUco、Marker Grid
共用这一接口，序号基于工具库顺序，不按图像位置重新排序。
`evaluate_corner_visits()` 比较同一坐标系中的独立实测 TCP 点，保留遗漏、失败和乱序访问。
生成几何点不授权运动：控制权、工具变换、接触检测、可达性、运动停止和恢复由上层负责。

板位姿、遮挡过滤、相机修正和弹性接触模型见[角点与接触测量](../../docs/guides/corner-metrology.md)。
