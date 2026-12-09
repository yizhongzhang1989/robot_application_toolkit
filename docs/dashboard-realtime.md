# Dashboard 实时运动控制

Piper 与 Nero 共用 `web/realtime_control.js`、`control_session.js` 和
`realtime_worker.js`。关节数量、顺序及限位来自机器人 `info`；没有按品牌或六轴／
七轴分支。页面只产生现有 `servo_joints` / `servo_pose` 指令，经 Dashboard 的
ROS 代理进入相同的控制权、运动门与标准 forward position 控制器。

实时反馈只在显示值发生变化时更新控件，不重复写入下拉选项的属性或文字，避免
打开的原生菜单被高频反馈重建而闪烁。页面入口、嵌套模块及发送 Worker 使用同一
内容版本；共享脚本更新后，普通刷新即可加载新版本。

使能后选择“关节滑块”，按住滑块直接设置该关节的目标角度，其余轴使用本次
拖动开始时的实测位置。默认范围为当前位置 ±10°，可选择模型的全行程范围。
松开后保持实测姿态，下一次拖动重新从反馈开始；滑块不是定时轨迹输入。
键盘方向键也可以调整滑块，松键结束本次控制。

选择“TCP 平移”后拖动三维视图中的 X/Y/Z 箭头；选择“TCP 旋转”后拖动相应
圆环。目标以基座坐标系的位置和 xyzw 四元数发送，完整覆盖 TCP 六维位姿。
实际机器人模型始终依据反馈绘制，操作手柄表示本次请求目标。不可达目标由机器人
IK 拒绝并结束本次控制，不改成关节旁路。关闭实时控制后恢复普通观察操作。

发送频率默认 30 Hz，可在 10–100 Hz 范围调整；若机器人声明更短的流超时，则
最低频率相应提高。该数值是 Dashboard 目标发送频率，不是 controller_manager 或
电机内部控制频率。页面另显示最近的实际确认频率；网络、ROS 及 IK 延迟可能使它
低于设定值，不提供硬实时保证。单个请求未返回时不叠加请求，新输入覆盖待发目标，
不积压鼠标事件，也不补发错过的周期。

网络生产者在独立 Web Worker 中运行，避免 WebGL 绘制阻塞发送周期。只有当前
明确的拖动会话可以向它提供目标；主页面必须持续发送手势心跳，500 ms 没有心跳
便结束。原有机器人流超时和硬件看门狗仍独立生效，没有因网页渲染而放宽。
实时操作时降低视图阴影开销；三维绘制与机器人执行循环彼此独立。

松开、Esc、窗口失焦、页面隐藏、反馈失效、坐标修订变化、控制权撤销及物理接管
都会结束本次会话。结束通过带原令牌的 `release_control` 在控制器中停止并撤销
令牌；迟到的旧采样不能重新使能。它也不能停止后续取得控制权的其他生产者。
网络错误不重试运动；恢复网络或重新打开页面不会继续旧拖动。独立 Dashboard
关闭不关闭 headless 控制器，生产任务和其他客户端继续遵守同一 ROS 契约。

## Piper 与 Nero SpaceMouse 输入

两款机器人的独立 Dashboard 后台均只读订阅标准 `/spacenav/joy`（`sensor_msgs/Joy`），
复用已有 ROS context，随 Dashboard 退出清理。SpaceMouse 与 Dashboard 必须在
相同 DDS domain 中，并使用一致的发现设置（包括 `ROS_LOCALHOST_ONLY`）。这些设置
由工位／调用方统一提供，机器人子模块不覆盖。可以先运行
`ros2 launch spacemouse spacemouse.launch.py`，
也可以在 Dashboard 打开后再启动输入节点；Dashboard 不启动输入设备或机器人。

后台收到唯一发布者的新鲜六轴数据后，实时控制的 SpaceMouse 选项自动可选。
机器人显式使能后，选择 SpaceMouse 并点击“开始 SpaceMouse”，再将摇杆回中。
本次开始之后收到新的回中帧才允许发送速度。无需按住 SpaceMouse 按键，推拉控制
TCP 平移，扭转控制 TCP 旋转；基座坐标系中 axes 0–2 对应 XYZ，3–5 对应绕 XYZ。
输入死区 0.1，平移向量最大 0.02 m/s、角速度向量最大 0.1 rad/s，斜向输入也保持
同一向量限幅。沿用 `TeleopGate`，不加入新的 IK 或机器人控制通路。

回中发送零速度并保留当前会话；“停止 SpaceMouse”、Esc、窗口失焦或页面隐藏
结束并释放本次控制权。Worker 每个周期从后台获取当前输入，再经已有带令牌的
`/api/stream/twist` → ROS `servo_twist` 发送，不重复一个被冻结的非零目标。
输入时间戳必须非零、递增且与 Dashboard ROS 时钟相符；源消息年龄加本机接收后
经过时间须小于 150 ms，Worker 还计入本次读取耗时。订阅使用 BEST_EFFORT /
VOLATILE / depth=1，兼容可靠与尽力发布者，不接收持久化旧输入。

断流、重复/过期/未来时间戳、无效轴值、多个发布者或发布者更换均使本次控制结束；
瞬间失效后恢复也通过输入代次保留中断，不自动续跑。机器人反馈、坐标修订、
物理接管和租约仍遵守上述停止条件。重新点击开始并回中才能恢复。后台只负责观测，
打开页面、检测到话题及输入恢复均不申请租约、不使能机器人、不发送速度。
已有独立 teleop 生产者须先退出控制权，Dashboard 不抢占另一生产者。

只读诊断接口 `GET /api/input/spacemouse` 返回话题、可用性、原因、消息年龄、
输入代次、回中状态和已限幅速度，禁止缓存。控制仍由控制器唯一仲裁。当前使用标准
话题名，不自动选择任意 Joy 设备；自定义输入节点可将输出 remap 到 `/spacenav/joy`。

## 本地前端依赖

`web/TransformControls.js` 原样来自 Three.js **0.169.0** 的
`examples/jsm/controls/TransformControls.js`，与两套 Dashboard 已有的 Three.js
版本一致。来源：
<https://cdn.jsdelivr.net/npm/three@0.169.0/examples/jsm/controls/TransformControls.js>。
MIT 许可证随 `web/LICENSE-three.txt` 安装；该文件通过页面 import map 使用现有
`three` 模块，没有第二份 Three.js 运行实例，也不依赖运行时 CDN。

## 验证入口

隔离 DDS 域、构建并 source 后，用安装了 Playwright/Chromium 的 Python 运行：

```bash
ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1 ROBOT_TEST_STANDARD_CONTROL=1 \
ROBOT_TEST_BROWSER=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest \
  tests/test_dashboard_realtime_browser.py -q
```

用例使用实际鼠标／键盘、真实 HTTP、DDS 和 ros2_control，plant 明确为仿真。
真机结果及未验证范围另记在各机器人验证文档，不把仿真通过称为实物验收。

SpaceMouse 同环境执行 `tests/test_dashboard_spacemouse_browser.py`，对 Piper 和 Nero
分别发布合成 Joy，验证输入在线及离线时展开菜单无重复 DOM 改写、后启动输入发现、
开始前回中、TCP 平移/旋转、零速保持、Esc、断流、
过期输入、非法轴值、失焦、外部停止、发布者冲突和其他租约拥有者拒绝。
`tests/test_dashboard_spacemouse.py` 无需 ROS，验证消息年龄包含源时间、重复/未来
时间戳、回中、斜向速度范数以及输入恢复前后的代次隔离；原有 `test_teleop.py`
继续验证通用映射。实物 SpaceMouse 轴向、USB 拔插及真机运动本轮未验证。
