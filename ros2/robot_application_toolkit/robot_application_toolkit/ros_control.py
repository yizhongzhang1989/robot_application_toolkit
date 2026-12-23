"""Expose the controller's existing methods via a leased ROS transaction service."""

import json

from .control_transport import ControlDispatcher


class RosControlServer:
    def __init__(self, node, controller, *, control_scope=None, callback_group=None):
        from robot_application_interfaces.srv import Control

        if control_scope is None:
            from .control_lease import control_scope
        self.node = node
        self.dispatcher = ControlDispatcher(controller, control_scope)
        self.parameters = None
        if callable(getattr(controller, "validate_frames", None)):
            from .ros_parameters import RobotParameterServer

            self.parameters = RobotParameterServer(
                node,
                controller,
                control_scope=control_scope,
                server_instance=self.dispatcher.instance,
            )
        self.service = node.create_service(
            Control, "control", self._call, callback_group=callback_group
        )

    def _call(self, request, response):
        result = self.dispatcher.dispatch(
            {key: getattr(request, key) for key in request.get_fields_and_field_types()}
        )
        if request.operation == "info" and result["success"] and self.parameters:
            info = json.loads(result["result_json"])
            info["parameters_node"] = self.node.get_fully_qualified_name()
            result["result_json"] = json.dumps(info)
        for key, value in result.items():
            setattr(response, key, value)
        return response

    def close(self):
        if self.parameters:
            self.parameters.close()
        self.node.destroy_service(self.service)
