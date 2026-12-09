# 静止观测运动与实例运动学辨识

ROS 控制器声明 `per_motion_joint_tolerance` 时，`movej` 可附带逐轴
`joint_goal_tolerances`，每项必须在 `(0, 0.1]` rad，且 duration 必须为正。
HTTP 与原生 ROS 控制事务均支持，标准 `FollowJointTrajectory` 使用同一组值。
本地成功判断也使用该次值，结果记录实际使用的范围；未指定时恢复控制器默认值。
速度门槛、超时、租约、故障和停止语义保持有效，不修改全局设置。

`sampling.observation_targets` 从实测示教记录生成限位内缩目标；默认余量 0.1 rad、
到位范围 0.08 rad、最大调整 0.15 rad，原始关节位置独立保留。调用方还必须在运动
终态成功后独立确认静止，并将图像绑定实测关节。`observation_envelope` 核对 URDF
与全部记录的 FK，包含调整后的关节目标和点间路径，输出带 0.02 m 余量的 TCP 范围。
这些是观测采样范围，不是生产定位精度或物理防碰撞证明。

安装 `robot-application-toolkit[calibration]` 后，离线模块
`robot_application_toolkit.kinematic_calibration` 提供：

- `UrdfChain(path, base_link=..., tip_link=...)`：显式提取串联链，按关节身份计算
  名义或修正 FK；不连接机器人。支持固定、转动、连续转动和移动关节。
- `identify_kinematics(chain, joints, board_to_camera, splits, camera_to_tip=...,
  board_to_base=..., geometry=False)`：联合估计刚性外参与内部关节零位；
  `geometry=True` 另加入内部非零连杆原点向量的长度修正。
- `chain.export(new_path, result['parameters'], result['corrections'])`：导出独立
  实例 URDF，转动零位通过 joint origin 旋转体现，尺寸通过 origin 平移体现。
  关节限位、反馈数值和驱动零位不变，原模型不覆盖。

单位为 m/rad，矩阵将右侧坐标变换到左侧坐标；约束为
`FK(q) @ camera_to_tip @ board_to_camera = board_to_base`。`joints` 必须是曝光附近
静止时的实测值，不能使用运动目标。板/工具安装、相机内参、关节位置来源和模型
哈希应随数据集冻结；部署配置属于调用方的具体机器实例。

首末关节零位与未知基座/相机外参存在等价性，保持名义值。算法先拟合仅外参的
基线，再投影掉外参雅可比列空间，用秩与列选择只拟合可区分的模型参数。零位修正
限定约 ±5°、长度限定 ±10 mm，采用有限先验和稳健残差。报告保存奇异值、排除的
不可辨识参数、边界、每个拟合及验证视图误差；不能将等价解解释成唯一物理尺寸。

至少需要 12 个拟合和 6 个预先划定的验证位姿。验证图不参与优化。仅当验证组合误差
降低至少 10%、位置和方向误差均未明显变差、优化收敛且修正未到边界时，才设置
`validation_improved=true`。这只允许进一步实物验证，`physical_accuracy_verified`
仍为 false。建议分别比较零位与尺寸模型，保留验证误差较小且参数更少的候选；
用新视角复测后再显式部署到控制器和显示，不能自动改写所有同型号机器的 URDF。

## 冻结候选后的复测与安装

`identify_kinematics` 同时保存基线和修正模型的相机/板外参。调用方在结果的
`provenance` 中记录全部原始 `view_ids`、`source_hashes`、固定相机内参、安装身份及
工具坐标；随后使用新图像调用 `evaluate_kinematics(chain, identification, joints,
board_to_camera, view_ids=..., source_hashes=...)`。该函数不重新拟合任何参数，拒绝
少于六张、重复或与原辨识数据重叠的图像，并将结果绑定到辨识记录的规范 JSON 哈希。
全部视图误差均保留，`accepted` 只表示模型在这些新光学观测上通过比较。

显式部署文件结构为 `schema_version: 1`、`robot_instance_id`、`identification`
和 `independent_validation`；后两项分别保存上述两个 API 的完整结果。通用
`model_calibration.load_instance_calibration(nominal_urdf, file, instance_id=...)`
校验实例身份、名义模型、关节顺序、允许参数及边界、验证记录哈希和数据独立性，
返回紧凑描述和校正 URDF。`corrected_description(nominal_urdf, descriptor)` 让
控制器、ROS 描述和网页从同一描述重建一致的模型；不需要向浏览器暴露文件路径。
网格仍引用原资源，模型校正不修改反馈关节、执行器零点或关节限位。

运行时应把输出 `model_sha256` 纳入坐标身份，使旧标定和执行计划失效。Piper 的
标准 launch 已接入 `kinematic_calibration` 参数，且停用包含名义几何的专用 FK/IK，
统一使用校正链。其它型号可复用相同辨识和描述接口，再接入自身模型/launch；不得
只替换可视化模型。下一轮迭代保留全部旧记录，冻结新候选后再采独立图像复测。

旧示教轨迹中的关节测量可通过 `sampling.reproject_recorded_path` 重算位姿。
该接口校验模型哈希及工具/参考坐标不变，保留原位姿和关节值；上层须清空旧采样
计划并重新检查路径与工作空间。重投影不生成新的测量，不用于独立验证数据计数。
