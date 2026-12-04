"""Optional Redis persistence for the common parameter contract."""

import os

from robot_runtime_common.parameters import NodeConfig, ParameterSpec

from .redis_backend import RedisBackend


def connection_specs():
    return {
        "redis_host": ParameterSpec("127.0.0.1"),
        "redis_port": ParameterSpec(6379, minimum=1, maximum=65535),
        "redis_db": ParameterSpec(0, minimum=0),
        "redis_password_env": ParameterSpec("ROBOT_REDIS_PASSWORD"),
        "redis_key_prefix": ParameterSpec(
            os.getenv(
                "ROBOT_REDIS_PREFIX", "robot_status_domain_" + os.getenv("ROS_DOMAIN_ID", "0")
            )
        ),
        "redis_timeout_s": ParameterSpec(0.5, minimum=0.01, maximum=10.0),
    }


def backend_from(config):
    variable = config["redis_password_env"]
    return RedisBackend(
        host=config["redis_host"],
        port=config["redis_port"],
        db=config["redis_db"],
        password=os.getenv(variable) if variable else None,
        key_prefix=config["redis_key_prefix"],
        timeout_sec=config["redis_timeout_s"],
    )


class ParameterStore:
    def __init__(self, backend, node_name):
        self.backend, self.namespace = backend, "parameters" + node_name

    def load(self):
        entry = self.backend.get_entry(self.namespace, "values")
        if entry is None:
            return {}
        if not entry["persistent"] or not isinstance(entry["value"], dict):
            raise ValueError("Invalid saved parameter mapping")
        return entry["value"]

    def save(self, values):
        self.backend.set_status(self.namespace, "values", values, persistent=True)

    def close(self):
        self.backend.close()


def configure(node, specs, *, config_file=None, config_key=""):
    """Use in any ROS node; Redis is optional and disabled until explicitly selected."""
    connection = NodeConfig(
        node,
        {
            **connection_specs(),
            "parameter_store": ParameterSpec(
                os.getenv("ROBOT_PARAMETER_STORE", "none"), choices=("none", "redis")
            ),
            "state_store": ParameterSpec(
                os.getenv("ROBOT_STATE_STORE", "none"), choices=("none", "redis")
            ),
        },
        config_file=config_file,
        config_key=config_key,
    )
    store = None
    if connection["parameter_store"] == "redis" and any(spec.persist for spec in specs.values()):
        store = ParameterStore(backend_from(connection), node.get_fully_qualified_name())
    config = NodeConfig(node, specs, store=store, config_file=config_file, config_key=config_key)
    # Keep the bootstrap parameter callback object alive alongside the application config.
    config.connection = connection
    return config
