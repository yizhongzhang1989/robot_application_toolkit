# 工位应用基础接口（开发中）

`RobotClient` 增加 `frames()`、`gripper(width, effort)`、`freedrive(enabled)` 和 `acquire_control/renew_control/release_control`。尺寸为米，gripper effort 使用控制器声明的单位，不泛化为夹持力或力矩 SI 值。按 `info().capabilities` 判断能力，不按机器人型号分支。

控制器通过 `ControlLease` 与 `control_scope` 实现跨传输会话独占。HTTP header 为 X-Control-Token；WebSocket 使用同名连接 header；没有 token 的 ROS 或直接控制方法在租约期间拒绝。TTL 为 0.5–30 秒，推荐 3 秒并每秒以内续租。acquire 返回 token，状态输出不返回 token；客户端 close 不隐式释放。

控制器必须在自己的控制锁内完成授权检查与目标写入，在实时循环中消费 `take_expiration()` 并保持目标。计划计算前后都检查授权，避免计算期间租约变化后提交旧计划。外部 stop 总是允许，但结束当前租约并锁住自动续跑；持有者自己的 stop 可用于暂停并保留会话。此库只提供机制，不直接占用硬件或启动驱动。

`RosRobotClient` 以 RELIABLE/depth=1 订阅通用 JSON state，维护本地接收年龄；命令复用同一 HTTP API。没有新 ROS 反馈时不静默改用 HTTP 旧值。命名空间由工位提供，接收和源反馈年龄累加。

`tool_geometry` 提供当前 TCP 到实际尖端的刚体偏移、目标补偿和多姿态固定点标定。计算单位 m，四元数 xyzw；需要 NumPy（调用方安装或 calibration extra）。偏移相对传入的当前 TCP，不默认相对法兰。拟合要求转轴有足够变化，验证使用独立姿态；现场原始对应点和工具版本由工位保存。

`effort` 用空载/带料的有符号执行器反馈建立不重叠经验区间；离开已观测范围返回 uncertain。它不判断某种特定夹爪开合含义，不声称替代吸附压力传感器。注射器开合顺序、工件判断及失败恢复由工位决定。

## 可选的运行设置接口

`RobotClient.settings()` 读取控制器公布的字段、边界、当前值与 revision；
`configure_settings(changes, revision=...)` 显式更新支持的字段。此扩展不是所有
控制器都具备，未支持的服务应返回错误；客户端不推断能力、不保存配置、不自动应用。
控制器负责控制权、空闲/失能要求、边界和 revision 冲突检查。工位若临时调整停稳
等待，应保存原值、记录更新前后差异，并在释放任务前恢复；不能借此放宽位置容差
或宣称已有运动精度、负压或批量节拍验收。
