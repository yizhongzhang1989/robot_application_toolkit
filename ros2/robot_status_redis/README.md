# robot_status_redis

Local cross-process status and persistent parameter storage. Python clients talk
directly to Redis; ROS services and the optional web view use that same backend.
The service never starts Redis, flushes a database, changes Redis global settings,
or sends robot commands. Start a local Redis server before the service.

```bash
ros2 launch robot_status_redis robot_status.launch.py config_file:=/path/to/runtime.yaml
ros2 service call /robot_status/set robot_status_interfaces/srv/SetStatus \
  '{ns: arm_1, key: temperature, value: "23.5"}'
```

```python
from robot_status_redis import RobotStatusClient
client = RobotStatusClient(key_prefix="cell_a_hardware_domain_0")
client.set_status("arm_1", "pose", {"x": 0.1}, ttl_s=1.0)
client.set_status("settings/camera_1", "exposure", 1000, persistent=True)
client.get_status("arm_1", "pose")       # value, or None if absent/expired
client.get_entry("arm_1", "pose")        # value + original timestamp + persistent flag
client.list_status("arm_1")              # namespace/key -> envelopes
client.delete_status("settings/camera_1", "exposure")
client.shutdown()
```

Each client has its own connection and prefix; `timeout_sec` is a real socket
deadline. Connection/corruption failures raise `StoreError`, distinct from a
missing value. Strings (including namespace/key delimiters) are escaped. SCAN
replaces blocking KEYS. Writes/deletes update the persistent index and publish
change metadata atomically. `client.events()` yields a Redis PubSub subscription;
notifications have operation, namespace, key and revision. Rescan on reconnect
or missed revisions; PubSub is not a durable command queue. Key expiry is observed
by reads/age checks, not by a global keyspace-notification dependency.

The ROS node exposes `robot_status/{set,get,list,delete}` using the reference
request fields `ns`, `key`, `value`, plus `robot_status/events` and `health` topics.
ROS set values are JSON; namespaces `parameters`/`settings` (and their slash
children) persist by default, other ROS writes expire after `status_ttl_s` (5 s).
Python callers explicitly choose persistence/TTL. No motion command consumer is
provided. `get` returns the value; `list` includes original timestamps. `ns: ''`
lists all namespaces; empty delete key deletes one namespace. Deletion of a
namespace is a scan, not a transaction against concurrent writers.

Configuration follows `robot_runtime_common`: `redis_host`, `redis_port`,
`redis_db`, `redis_key_prefix`, `redis_timeout_s`, `redis_password_env` (environment
variable name, never a password in ROS parameters), `auto_save_file_path`,
`save_interval_s`, `persistent_namespaces`, `status_ttl_s`, `web_host`, `web_port`.
All service configuration is read-only. Prefix defaults include the ROS domain;
use distinct explicit prefixes for sites and sim/hardware modes. A Redis lease
allows only one service owner per prefix. Set `web_port: 0` to disable HTTP;
otherwise localhost:8005 offers `/api/status`, `/api/status/<namespace>`,
`/api/namespaces`, and DELETE `/api/status/<namespace>/<key>` or
`/api/namespace/<namespace>`. Browser cross-origin writes are rejected.

Set `auto_save_file_path` to enable atomic mode-0600 JSON snapshots (default off).
Only explicitly persistent values are included, and original timestamps survive
restoration. A live initialized Redis prefix wins over disk, so restarting this
node cannot resurrect deleted entries. After Redis loses the whole prefix, the
last complete disk snapshot is restored before clients start. Abrupt loss of both
processes can lose changes since the last snapshot (default interval 1 s); Redis
AOF can additionally be configured by the host administrator. Files must be
unique per prefix. Transient robot feedback is never restored or made fresh.

Node parameter persistence is opt-in via `parameter_store: redis`, using
`robot_status_redis.parameters.configure`. Only explicitly allowlisted mutable
parameters are restored/saved under `parameters/<fully-qualified-node>/values`.
Connection settings, credentials, device identity and robot enable/motion requests
are not auto-restored. Startup fails if an explicitly requested parameter store
is unavailable; later save failures are reported through `last_store_error`.

Launchers may supply defaults through `ROBOT_PARAMETER_STORE`, `ROBOT_STATE_STORE`
and `ROBOT_REDIS_PREFIX`. Explicit node configuration overrides these defaults.
`mirror.create_mirror(node, config, ttl_s=...)` creates a bounded background writer
when `state_store: redis` is enabled. It keeps only the latest pending sample,
retains its enqueue timestamp, subtracts queue age from TTL, and discards expired
samples. Feedback is written under `feedback/<fully-qualified-node>/state`, never
to the persistent snapshot. This channel does not carry raw images or commands.

Compared with `robot_dc` commit `94d4030db170edaa986b8d1243fd8ae27d45cffd`,
the namespace/key CRUD design, timestamps, direct Python client, auto-save/restore
and web query/delete functionality remain. Unsafe pickle is replaced with bounded
typed JSON for basic values, tuples, sets, bytes and finite numeric NumPy arrays.
Custom objects require an explicit JSON representation. Old pickle files are not
automatically imported. The separate `robot_status_interfaces` package avoids
mixing generated interfaces and Python distribution files. There is no global
client singleton, password argument, `flushdb`, or keyspace CONFIG SET.
