# robot_runtime_common

Explicit YAML/JSON configuration for reusable ROS nodes and ROS-free clients.
Adapted from the `robot_dc/common` design (reference commit
`94d4030db170edaa986b8d1243fd8ae27d45cffd`); each manager owns its configuration.

```python
from robot_runtime_common import ConfigManager
config = ConfigManager("/path/to/runtime.yaml")
config.get("shared.network.redis.host", "127.0.0.1")
config.get_robot("arm_1").get("network")
```

Set `config_file` on a ROS node (or `ROBOT_CONFIG_FILE` in its environment).
`config_key` selects a dotted section, otherwise `nodes.<fully-qualified-name>`
or native `/<node>/ros__parameters` is selected. `/**/ros__parameters` works too.
All nodes merge `shared.parameters` before their specific section. Lists replace
rather than append. `${VARIABLE}` must exist. `paths` mappings are resolved
relative to the file, or explicit `config_root`; no implicit home/workspace search.
The legacy top-level per-robot mapping and explicit `robots` map/list are supported.
For deployment inventories, use `expand_environment=False`: `node_parameters()`
then expands only the selected section, so unrelated device placeholders do not
require credentials before that device is selected.

```yaml
shared:
  parameters:
    redis_host: 127.0.0.1
    redis_key_prefix: cell_a_sim_domain_187
nodes:
  /cell/camera_wrist:
    stream_fps: 10.0
robots:
  arm_1:
    network: {namespace: /arm_1}
```

`parameters.NodeConfig` declares typed `ParameterSpec`s. Defaults < `config_defaults`
(JSON mapping supplied by a launcher) < saved mutable
parameters < shared/node file settings < ROS launch/CLI overrides. Parameters
are read-only unless explicitly mutable. Validation rejects wrong types, ranges
and non-finite numbers. Applications read accepted parameter values; rejected
transactions do not change behavior or persistence. Only specs with `persist=True`
are saved by an optional store, after commit (within 0.5 s), and on clean close.
Changing a read-only setting requires restart. Config-file reload is explicit and
does not silently reconfigure a running node. Use standard `ros2 param` to inspect
and set values, and `ros2 param dump` to export accepted parameters.

`robot_status_redis.parameters.configure` adds the Redis store to this contract.
Importing the core package does not import ROS, Redis, or start any device.

Native/C++ nodes can use `cli.native_parameters(file, '/node')` in a launch file,
or `robot-config --config-file FILE --node /node --output NEW.yaml` to export the
same selected configuration as standard ROS parameter YAML. Existing files are
not overwritten. Node identity and device-specific startup behavior remain the
responsibility of the caller.

## ROS 设备目录

`devices` / `ros_devices` 提供版本化设备声明、实例冲突及过期处理，供工位和独立视觉
节点共用；`feedback.validate_state` 校验基础机器人反馈。这些实现从工位参考包迁入，
旧工位导入保留兼容转发，不维护第二份代码。导入不初始化 ROS；声明和订阅需显式创建。
