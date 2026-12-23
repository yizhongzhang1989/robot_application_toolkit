"""Standard ROS parameter services backed by the actual controller configuration.

Robot values are read from the controller, not an eventually consistent shadow
parameter dictionary. Regular node parameters retain rclpy's normal handlers.
Request-only transaction context is never retained or emitted as parameter events.
"""

import os
import time
from array import array

from .configuration_parameters import CONTEXT, READ_ONLY, ConfigurationParameters


class RobotParameterServer:
    def __init__(self, node, controller, *, control_scope, server_instance):
        from rcl_interfaces import srv
        from rcl_interfaces.msg import ParameterEvent
        from rclpy.qos import qos_profile_parameter_events

        self.node = node
        self.controller = controller
        self.scope = control_scope
        self.instance = server_instance
        self.configuration = ConfigurationParameters(controller)
        self.node_name = node.get_fully_qualified_name()
        self._initial_parameters()
        self.events = node.create_publisher(
            ParameterEvent, "/parameter_events", qos_profile_parameter_events
        )
        # Replace the six default parameter services with the same standard
        # types/names. All non-robot parameters still delegate to the node API.
        names = {
            "get_parameters": srv.GetParameters,
            "get_parameter_types": srv.GetParameterTypes,
            "describe_parameters": srv.DescribeParameters,
            "list_parameters": srv.ListParameters,
            "set_parameters": srv.SetParameters,
            "set_parameters_atomically": srv.SetParametersAtomically,
        }
        endpoints = {self.node_name + "/" + name for name in names}
        for service in tuple(node.services):
            if node.resolve_service_name(service.srv_name) in endpoints:
                node.destroy_service(service)
        self.services = [
            node.create_service(
                kind, self.node_name + "/" + name, self._guard(getattr(self, "_" + name))
            )
            for name, kind in names.items()
        ]
        self._last = self.configuration.snapshot()
        self.timer = node.create_timer(0.2, self._poll)

    def _guard(self, handler):
        def guarded(request, response):
            try:
                return handler(request, response)
            except Exception as error:
                # Standard read services have no error field; an empty response
                # reports unavailable data instead of publishing a stale mirror.
                self.node.get_logger().warning(
                    "Parameter read unavailable: " + type(error).__name__
                )
                return response

        return guarded

    def _poll(self):
        try:
            self._publish_external_changes()
        except Exception:
            pass  # Feedback/state exposes the failure; never invent parameter values.

    def _initial_parameters(self):
        from rcl_interfaces.msg import ParameterDescriptor
        from robot_runtime_common.config import ConfigManager
        from robot_runtime_common.parameters import bootstrap_parameter

        configured = {}
        path = bootstrap_parameter(self.node, "config_file", os.getenv("ROBOT_CONFIG_FILE", ""))
        key = bootstrap_parameter(self.node, "config_key", "")
        root = bootstrap_parameter(self.node, "config_root", "")
        if path:
            configured = ConfigManager(
                path, root=root or None, expand_environment=False
            ).node_parameters(self.node_name, key=key)
        current = self.configuration.snapshot()
        selected = {k: v for k, v in configured.items() if self.configuration.owns(k)}
        if any(k in CONTEXT for k in selected):
            raise ValueError("Transaction context cannot be loaded from configuration")
        updates = {}
        for name in current.keys() | selected.keys():
            default = selected.get(name, current.get(name))
            value = self.node.declare_parameter(
                # The controller-backed services own runtime writes. During
                # construction the original node services must not accept a
                # shadow-only update before those services are replaced.
                name,
                default,
                ParameterDescriptor(read_only=True),
            ).value
            if isinstance(value, array):
                value = value.tolist()
            if value != current.get(name):
                updates[name] = value
        if updates:
            # Startup overrides follow the same interlocks and never enable the robot.
            with self.scope(None):
                self.configuration.apply(updates)

    def close(self):
        self.node.destroy_timer(self.timer)
        for service in self.services:
            self.node.destroy_service(service)
        self.node.destroy_publisher(self.events)

    def _values(self):
        result = {
            name: self.node.get_parameter(name).value
            for name in self.node.get_parameters_by_prefix("")
            if not self.configuration.owns(name)
        }
        result.update(self.configuration.snapshot())
        return result

    @staticmethod
    def _parameter(name, value):
        from rclpy.parameter import Parameter

        return Parameter(name, value=value)

    def _get_parameters(self, request, response):
        with self.controller._lock:
            values = self._values()
            response.values = [
                self._parameter(name, CONTEXT.get(name, values.get(name))).get_parameter_value()
                for name in request.names
            ]
        return response

    def _get_parameter_types(self, request, response):
        with self.controller._lock:
            values = self._values()
            response.types = [
                int(self._parameter(name, CONTEXT.get(name, values.get(name))).type_)
                for name in request.names
            ]
        return response

    def _describe_parameters(self, request, response):
        from rcl_interfaces.msg import ParameterDescriptor

        with self.controller._lock:
            values = self._values()
            settings = self.configuration.settings()
            descriptors = []
            for name in request.names:
                if not self.configuration.owns(name) and self.node.has_parameter(name):
                    descriptors.append(self.node.describe_parameter(name))
                    continue
                field = settings["fields"].get(name, {})
                description = (
                    "Relative to flange; metres and quaternion xyzw"
                    if name.startswith("tcp.")
                    else ""
                )
                if field:
                    description = f"{field.get('label', name)}; {field.get('unit', '')}; requires {field.get('mode', 'idle')}"
                    if field.get("nullable"):
                        description += "; zero means disabled/unlimited"
                if name in CONTEXT:
                    description = "Request-only transaction context; never saved or published"
                descriptors.append(
                    ParameterDescriptor(
                        name=name,
                        type=int(self._parameter(name, CONTEXT.get(name, values.get(name))).type_),
                        read_only=name in READ_ONLY,
                        description=description,
                    )
                )
            response.descriptors = descriptors
        return response

    def _list_parameters(self, request, response):
        from rcl_interfaces.msg import ListParametersResult

        with self.controller._lock:
            names = []
            prefixes = request.prefixes or [""]
            for name in sorted(self._values()):
                for prefix in prefixes:
                    if name != prefix and prefix and not name.startswith(prefix + "."):
                        continue
                    relative = name[len(prefix) + 1 :] if prefix else name
                    if request.depth == 0 or len(relative.split(".")) <= request.depth:
                        names.append(name)
                    break
            response.result = ListParametersResult(
                names=names,
                prefixes=sorted({n.rsplit(".", 1)[0] for n in names if "." in n}),
            )
        return response

    def _set_parameters(self, request, response):
        # Standard non-atomic semantics: one result per input. Context cannot
        # authenticate a separate request; owners must use the atomic service.
        response.results = [self._set([parameter]) for parameter in request.parameters]
        return response

    def _set_parameters_atomically(self, request, response):
        response.result = self._set(request.parameters)
        return response

    def _set(self, parameters):
        from rcl_interfaces.msg import SetParametersResult
        from rclpy.parameter import Parameter

        try:
            parsed = [Parameter.from_parameter_msg(p) for p in parameters]
            updates = {
                p.name: p.value.tolist() if isinstance(p.value, array) else p.value for p in parsed
            }
            if len(updates) != len(parsed):
                raise ValueError("Duplicate parameter names")
            if not any(self.configuration.owns(name) for name in updates):
                return self.node.set_parameters_atomically(parsed)
            if any(not self.configuration.owns(name) for name in updates):
                raise ValueError(
                    "Do not mix robot configuration and node infrastructure parameters"
                )
            context = {k: updates.pop(k) for k in CONTEXT if k in updates}
            if not updates:
                raise ValueError("Transaction context must accompany configuration values")
            for name, value in context.items():
                if type(value) is not type(CONTEXT[name]):
                    raise ValueError("Invalid transaction context type")
            instance = context.get("transaction.server_instance", "")
            token = context.get("transaction.control_token", "")
            if (instance and instance != self.instance) or (token and not instance):
                raise RuntimeError(
                    "Controller instance changed or missing; re-establish the session"
                )
            deadline = context.get("transaction.deadline_unix", 0.0)
            if deadline and not 0 < deadline - time.time() <= 30:
                raise RuntimeError("Parameter request expired")
            with self.controller._lock, self.scope(token or None):
                # Check again after waiting for the controller lock.
                if deadline and time.time() >= deadline:
                    raise RuntimeError("Parameter request expired")
                self.configuration.apply(
                    updates,
                    frames_revision=context.get("transaction.frames_revision"),
                    settings_revision=context.get("transaction.settings_revision"),
                )
                # Event delivery is best effort; a publication failure must not
                # turn an already committed parameter update into a rejection.
                self._poll()
            return SetParametersResult(successful=True)
        except Exception as error:
            return SetParametersResult(successful=False, reason=str(error))

    def _publish_external_changes(self):
        from rcl_interfaces.msg import ParameterEvent

        with self.controller._lock:
            current = self.configuration.snapshot()
            if current == self._last:
                return
            event = ParameterEvent(node=self.node_name, stamp=self.node.get_clock().now().to_msg())
            for name, value in current.items():
                if name not in self._last:
                    event.new_parameters.append(self._parameter(name, value).to_parameter_msg())
                elif value != self._last[name]:
                    event.changed_parameters.append(self._parameter(name, value).to_parameter_msg())
            for name in self._last.keys() - current.keys():
                event.deleted_parameters.append(self._parameter(name, None).to_parameter_msg())
            self.events.publish(event)
            self._last = current
