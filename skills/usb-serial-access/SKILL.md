---
name: usb-serial-access
description: "为 Linux 工位的 USB 转串口、USB-RS485 或 CH340 排查 tty 消失、brltty 抢占和权限不持久，核对物理端口与 VID:PID，预览或安装仅匹配该设备的 udev 规则。用于设备授权和稳定别名，不用于操作继电器或机器人。"
---

# USB 串口持久授权

适用 Linux、systemd-udev ≥ 247、Python ≥ 3.10。脚本按**物理插口 + VID:PID** 匹配
单串口转换器；不依赖 tty 编号。同型号无序列号设备插在同一口时无法区分。

1. 核对使用设备的实际账户、USB 位置及型号。用 `lsusb -t`、`lsusb`、
   `ls -l /dev/serial/by-path/` 和 `udevadm info -a -n /dev/ttyUSB0`（替换实际 tty）
   寻找同一父设备的 KERNELS、idVendor 和 idProduct。没有 tty 时结合
   `journalctl -k -b -g 'ch341|ttyUSB|ttyACM|brltty'` 及
   `/sys/bus/usb/devices/<插口>/{idVendor,idProduct}` 确认。多个候选不能按顺序猜。
2. 在技能目录以目标账户运行下列示例，替换三个值。默认只预览，不需要 sudo。

   ```bash
   python3 scripts/serial_access.py --usb-port 3-4.4 --vid-pid 1a86:7523 --alias cell-bus1
   ```

   仅在日志显示 brltty 抢占，且 `udevadm info -q property -p /sys/bus/usb/devices/<插口>`
   中 `SYSTEMD_WANTS=brltty-udev.service` 时追加 `--exclude-brltty`。这是针对
   Ubuntu 22.04 的 85-brltty.rules 的精确覆盖，不卸载、屏蔽或停止全机服务。
   若 tty 已消失，确认是单接口 USB 转串口后再应用；未核实的多接口设备另行处理。
3. 只在任务包含持久授权时，对照预览里的账户、设备、别名和规则文件，加 `--apply`
   执行同一命令。脚本内部调用 sudo；由用户在本机完成验证。已有规则冲突时停止，
   不覆盖。规则仅给指定设备设置所有者和 0660 权限，不授予所有串口权限。
4. 用 `ls -l /dev/<别名>`、`ls -lL /dev/<别名>` 和目标账户的 `test -r`、`test -w`
   验证。已存在的 tty 只触发该设备的 change；brltty 已运行且占用时，安排停机、
   关闭串口占用程序后，拔下再插回原口，确认未再被抢占。不要为验证擅自中断在用设备。
   分别报告当前权限、重插/重启实测范围和未确认项。串口可读写不代表总线通信正常。
5. 若有明确回滚需求，只删除本次新装的 `/etc/udev/rules.d/71-<别名>.rules` 和可选的
   `86-<别名>.rules`，执行 `sudo udevadm control --reload-rules`，在停机时重插核验。
