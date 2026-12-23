# 从像素到机器人平面坐标

本库不把像素值当作机器人毫米坐标。当前已按用户授权提供 LR41 名义尺寸估计模式，见 [直接启动](../../third_party/industry_cv/examples/button_battery/README.md)。它能输出工作平面毫米坐标；相机内参、机器人对应点和基座高度以后可用实测值替换。

适用条件：相机和机器人基座关系固定、电池平放于同一已知平面、姿态近似正视。手持相机/眼在手上且拍照位姿变化时，需要上层根据机器人位姿和手眼标定计算变换。堆叠物料或高度变化需要额外深度信息。

## 获取标定

1. 固定拍照位姿、焦距和分辨率。镜头畸变明显时，用棋盘/标定板得到 `camera_matrix` 与 `distortion`；本接口对点进行去畸变。
2. 在**电池待抓取表面同一高度**布置标定点，覆盖整个取料区。记录至少 4 个非共线图像中心 `[u,v]` 及其实际机器人基坐标 `[x_mm,y_mm]`。建议 9 个或更多，含四周和中部。顺序一一对应。
3. 独立测量 `plane_z_mm`，填入机器人坐标系名称。不要用电池型号或目测板宽猜测标定。
4. 写入总仓库本地 `points.json`，调用下面命令；保留原始对应点及镜头/机器人/日期/拍照位姿元数据。
5. 使用**未参与拟合**的点验证误差，达到工艺容差后再接机器人。先验证单位、轴向、目标中心，再在上层实施抓取验证。

格式示意（以下全为合成演示数值，不能用于当前现场）：

```json
{
  "pixels": [[100,100],[900,100],[900,700],[100,700],[500,400]],
  "xy_mm": [[0,0],[160,0],[160,120],[0,120],[80,60]],
  "image_size": [1920,1080],
  "frame_id": "robot_base",
  "plane_z_mm": 25,
  "max_error_mm": 0.5
}
```

```bash
robot-calibration calibrate /path/to/site/points.json --output /path/to/site/plane.json
industry-cv stream --config /path/to/site/vision.json \
  --calibration /path/to/site/plane.json --frames 120
```

有镜头标定时，为 points.json 添加 `camera_matrix`（3×3）和 `distortion`（4/5/8/12/14 项），必须同时提供。所有像素点及 ROI 都使用原始图像坐标，内部只对投影点去畸变；不要再给已经去畸变的图像重复应用该标定。

拟合使用全部点并检验每个残差，不通过随机剔除坏点来隐藏错误测量。4 个点可产生近乎零残差，这**不能证明**物理定位精度。拟合点凸包之外不输出位置，分辨率改变拒绝投影。改动相机、焦距、拍照位姿、机器人基座关系或目标高度后，重新标定。

对于大视角倾斜，椭圆图像中心不等于真实圆心的严格投影；当前检测器以较高轴比限制倾斜程度。精密应用需要近正视成像与独立定位精度实验，或扩展到整平图像/圆锥曲线姿态算法。

## 用独立点验收坐标

拟合后的文件保存 `fit_pixels`，用于检查验收位置是否重复使用拟合位置。另行测量未参与拟合的点，写入 `validation.json`。建议覆盖中心、四周、实际抓取区域，数量和允许误差按现场工艺确定。

```json
{
  "pixels": [[300,250],[700,250],[500,550]],
  "xy_mm": [[40,30],[120,30],[80,90]],
  "image_size": [1920,1080],
  "frame_id": "robot_base",
  "plane_z_mm": 25,
  "max_error_mm": 0.5
}
```

上面的数值仅用于配合前面的合成示例演示，必须替换为真实独立测量。

```bash
robot-calibration validate-calibration /path/to/site/validation.json \
  --calibration /path/to/site/plane.json --output /path/to/site/validation-report.json
```

输出逐点期望/预测 XY、毫米误差、RMSE、最大误差、允许误差、坐标系和标定内容 SHA-256。此命令不重新拟合，不修改原标定。坐标系、平面高度、分辨率不同或点越界时报告输入错误；同一误差集不跨坐标系比较。

退出码 0 表示所提交点均在容差内，且未复用拟合位置；退出码 3 表示验证未通过，报告保留具体原因；退出码 2 为输入错误。默认距任何拟合点不足 1 像素的验证点视为复用，可用 JSON 的 `min_separation_px` 显式设置。旧标定文件若没有 `fit_pixels`，仍可做投影，但无法证明验证位置独立，报告不会通过；用保存的真实原始对应点重新拟合后再验证。

位置不重复只是独立测量的必要条件。工具不能证明机器人坐标确实由独立测量获得。通过结果仅覆盖这些样本点的 XY，不能证明整片工作区、Z、高度误差、TCP、图像识别或实际抓取成功。上层应将报告与原始对应点、当前相机安装状态及工艺要求一并使用；验证不会自动改变 `VisionPipeline` 的视觉 `pickable` 结果。

## 网格标记中心

`CameraCalibration.observe_marker_centers(image)` 仅适用于 `grid_board`，复用原生检测和
完整板序号。返回原有 `observe()` 字段，并增加 `markers` 列表，按 `id` 排序；每项有
`corner_indices`、`corners_px`、`center_px` 与 `board_center_m`。未检测到板或没有完整
有效标记时列表为空。部分、裁切、自交和退化四边形不输出中心。

`center_px` 是原图四角的透视对角线交点，不是四个像素的平均值；尚未校正镜头畸变。
`board_center_m` 使用原生板几何，不能当作机器人坐标。接口不读取设备、不发出运动，
不接受标定或证明接触；上层负责选择目标、图像来源/时效、畸变和坐标转换。

## 网格标记身份

`CameraCalibration.observe_marker_identities(image)` 单独回答当前图像中哪些网格标记
仍能解码。对称交点受阴影影响时，标记编码可能仍然清晰，但对应标定角点会被原有质量
检查拒绝。此接口保留解码器的边界四边形，不经过额外的对称交点细化或对比度检查；
`observe()` 和 `observe_marker_centers()` 的行为及质量门槛不变。

返回 `found`、`pattern_sha256`、`image_size` 和按原生 ID 排序的 `markers`；每项仅含
`id` 和四个 `corners_px`。重复身份全部排除并列入 `ambiguous_marker_ids`，不属于本板的
解码 ID 列入 `out_of_board_marker_ids`。裁切、自交或退化边界不输出。`found` 只表示
至少存在一个有效身份，调用方仍须核对指定目标是否在列表中。

`corner_source="decoded_marker_boundary"`、`calibration_corners_accepted=false`、
`lens_distortion_corrected=false` 和 `motion_authorized=false` 明确其用途：边界用于
身份观测，不能替代精密标定角点、机器人坐标或接触证据。此接口无跨帧缓存；目标遮挡或
解码失败时不会沿用旧身份。图像时效、目标选择及独立板位姿质量由上层验证。

## 显式区域编码读取

`CameraCalibration.decode_marker_region(image, corners_px)` 在调用方提供的四边形内
读取当前图像编码。可用于外侧阴影将黑边框连接到其他物体、使通用轮廓提取失败但
编码仍可见的情况。只接受 `grid_board`、uint8 灰度／BGR 图像及图像内四个顺时针
角点（图像 y 轴向下，起始顶点任意）。调用方负责区域提案及图像时效；该方法没有
预期 ID 参数，不根据板上位置赋予身份，不依赖前一帧，也不由其他观测入口自动调用。

每条原图边至少覆盖每编码单元两像素。透视展开后按每单元十像素采样，取中间 60%
区域；Otsu 二值分类须满足黑白单元均值间距至少 40 RGB8、每单元像素一致性至少
90%、全部边框单元为黑。内部编码必须与配置字典零误码匹配，不能修补遮挡的编码。
这不是镜头去畸变；过小、低对比、混合单元、坏边框及无精确字典匹配均返回拒绝原因。

输出含 `found`、实际 `decoded_id`、字典 `rotation`、`region_corners_px`、质量统计
及 `rejection_reason`。解出板外 ID 时保留该 ID，`found=false`。板内其他 ID 正常
返回，调用方须再核对目标；本方法不能判断同一帧其他区域是否有重复 ID。区域来源为
`corner_source="provided_region"`，始终保留 `boundary_detected=false`、
`calibration_corners_accepted=false`、`motion_authorized=false`，不输出精密中心
或机器人坐标。区域提案、编码识别、标定质量与实物接触证据应分别记录。
