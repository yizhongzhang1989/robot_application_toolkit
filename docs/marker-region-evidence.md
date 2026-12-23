# 标记区域的直接识别与部分采样证据

`CameraCalibration.propose_marker_region(image, marker_id, camera_matrix, distortion,
minimum_corners=..., maximum_reprojection_rms_px=...)` 从**传入图像重新检测**原生板
角点，排除目标的四个角点后，以剩余全部对应求解 PnP，再投影目标的原生几何。
两个质量限制都是必填的关键字参数；角点数量在排除目标之后计算，不按残差挑选点。
该方法校验完整板中的角点身份、物理几何、图像尺寸与范围，拒绝超限残差、相机后方
或图像外的目标，以及非顺时针凸四边形。目标本身可以不可见。

返回 `region_corners_px`、`excluded_target_corner_indices`、`source_corner_indices`、
本帧 `board_observation` 和 `board_pose`（含全部拟合点残差），并记录调用方限制。
`marker_id` 只选择要投影的板区域，不能作为该图像已识别出的身份；
`target_identity_decoded` 和 `boundary_detected` 始终为 `False`。
投影允许超出可见角点的凸包，因此小的拟合残差不保证目标区域的投影精度，也不验收
相机模型。调用方负责内参来源、图像时效、遮挡、独立投影验证和任务条件。

```python
proposal = calibration.propose_marker_region(
    image, marker_id, camera_matrix, distortion,
    minimum_corners=minimum_corners,
    maximum_reprojection_rms_px=maximum_reprojection_rms_px,
)
evidence = calibration.inspect_marker_region_codes(image, proposal["region_corners_px"])
```

`CameraCalibration.decode_marker_region(image, corners_px)` 在调用方提供的顺时针
四边形内读取码元。四边形起点可循环变化；它是区域提案，不是已经检测出的边界。
严格识别要求全部码元的一致性、对比度、完整黑边及字典零误码匹配。该方法不接收
预期 ID，不自动回退到部分匹配，也不输出机器人运动授权。

`cell_evidence` 记录整流区域中的逐单元灰度、二值采样、像素一致性、不确定位置和
非黑边框位置。行列从提案的首角开始，包含边框。源图分辨率不足时不进行采样，
也不返回该字段；上采样不会补足原始分辨率。

```python
evidence = calibration.inspect_marker_region_codes(image, proposed_corners_px)
strict = evidence["strict_decode"]
candidate = evidence["unique_compatible_candidate"]
# candidate 只描述已知码元相容性。strict["found"] 可能仍为 False。
```

`inspect_marker_region_codes` 保留一次完整严格识别的原始结果，另外将数据区域中
达到既有像素一致性阈值的采样与**整个字典及每个码的四种旋转**比较。它不填补
不确定码元、不纠正已知码元，也不只搜索调用方板上已有的 ID。

| 字段 | 含义 |
| --- | --- |
| `analysis_available` | 已有足够源分辨率，完成了码元采样与比较 |
| `known_data_cells` / `total_data_cells` | 达到像素一致性阈值的数据码元数／总数 |
| `unknown_data_cells` | 数据区域内未知码元的 `[row, column]`，不含边框偏移 |
| `known_cell_contrast` | 已知白码元最小均值减去已知黑码元最大均值；缺任一类则为 `None` |
| `zero_mismatch_candidate_count` | 在全部已知数据码元上没有矛盾的码与旋转组合数 |
| `unique_compatible_candidate` | 恰有一个零矛盾组合时返回 ID、逆时针四分之一转次数及板成员标志；否则为 `None` |
| `minimum_mismatch_count` / `second_candidate_mismatch_count` | 字典全部组合中最小／次小的已知码元矛盾数 |
| `candidate_margin_bits` | 次小矛盾数减最小矛盾数；不是概率或独立置信区间 |

唯一候选可以出现在低对比度、非黑边框或板外 ID 的情况下。这些情况仍保存在
`strict_decode`；`known_cell_contrast_passed` 也单独记录。不能仅检查候选非空就
声称完整标记检测或身份验收。返回值的 `partial_identity_accepted`、
`code_bits_repaired` 和 `motion_authorized` 始终为 `False`。

采样、区域提案、相机模型、时效及遮挡的来源由调用方记录。部分证据是否足够支撑
某项任务，需由该任务明确规定并独立验证；本接口不修改既有检测、标定或运动入口。
