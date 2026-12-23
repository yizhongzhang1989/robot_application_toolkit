# 独立 Modbus RTU 节点

由 `robot_application_interfaces` 生成 `ModbusRequest`，由 `robot_application_toolkit`
提供 `modbus_rtu` 进程和 `ModbusDevice` 客户端。参考
[robot_dc 的总线与设备分层](https://github.com/yizhongzhang1989/robot_dc/tree/94d4030db170edaa986b8d1243fd8ae27d45cffd/colcon_ws/src/modbus_driver)，
不要求安装该工程，接口类型不与之混用。构建、source 后运行：

```bash
# 仿真，内存按从站和表隔离，初值全零
ros2 run robot_application_toolkit modbus_rtu --ros-args -r __ns:=/bench
# 另一终端
ros2 service call /bench/modbus_rtu/request robot_application_interfaces/srv/ModbusRequest \
  '{mode: sim, slave_id: 1, function_code: 3, address: 0, count: 2}'
```

一条物理总线只启动一个节点。多个从站共享同一个服务，另一条总线换 namespace。
硬件参数为 `-p mode:=hardware -p port:=/dev/...`，使用明确的 Linux 串口，
不扫描、不回退仿真。默认 `baudrate=9600`、8 位、`parity=none`（可选 even/odd）、
`stopbits=1`、`timeout_s=0.25`。按最长返回帧和波特率设置超时。
启动时用 flock 排除另一协作进程；串口拔插后核对设备再重启节点。参数启动后只读。
稳定别名、无桌面登录时的权限和 brltty 冲突见
[USB 串口持久授权](../../skills/usb-serial-access/SKILL.md)。

`~/request` 同步串行执行，不排队重试。请求 mode 必须匹配服务端，从站号 1–247，
地址从零开始。FC01/02 读 1–2000 位，FC03/04 读 1–125 字，values 为空；
FC05/06 写一个位（0/1）或 16 位字，count=1，values 只有一个元素。
默认只读。写须通过字符串参数 `writable` 逐项声明 `从站:功能码:地址`，用空格分隔，
如 `-p "writable:='7:5:0 9:6:12'"`，还须提供未过期的 `deadline_unix`（秒）。
它限制开始发送的时间，不能撤销已经发送的命令。读允许零截止时间。
写授权是地址限制，不区分 DDS 调用者；在可信域运行。

`success` 仅在协议校验通过时为真；`values` 为读出的位/字或写回显，失败见 `error`。
无广播、无任意原始帧、不自动重写。超时后实际输出未知，设备层须独立核对。
纯 Python 设备可在多线程 executor 的互斥回调组中使用：

```python
from robot_application_toolkit.modbus_node import ModbusDevice

device = ModbusDevice(node, "/bench/modbus_rtu/request", "sim", slave_id=7, timeout_s=1.0)
# 从已 spin 的节点回调中调用；回复使用单独回调组，至少需要两个线程
words = device.request(3, 0, count=2)
```

客户端等待有上限，服务未发现、协议错误或超时抛出 OSError。调用端应让等待上限
覆盖串口超时和总线竞争，并在设备层处理量纲、联锁、写后读回和状态失效。
