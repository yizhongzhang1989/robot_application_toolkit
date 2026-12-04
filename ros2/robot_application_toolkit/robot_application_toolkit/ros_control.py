"""Expose the controller's existing methods via a leased ROS transaction service."""

from .control_transport import ControlDispatcher


class RosControlServer:
    def __init__(self, node, controller, *, control_scope=None, callback_group=None):
        from robot_application_interfaces.srv import Control

        if control_scope is None:
            from .control_lease import control_scope
        self.node = node
        self.dispatcher = ControlDispatcher(controller, control_scope)
        self.service = node.create_service(
            Control, "control", self._call, callback_group=callback_group
        )

    def _call(self, request, response):
        result = self.dispatcher.dispatch(
            {key: getattr(request, key) for key in request.get_fields_and_field_types()}
        )
        for key, value in result.items():
            setattr(response, key, value)
        return response

    def close(self):
        self.node.destroy_service(self.service)
