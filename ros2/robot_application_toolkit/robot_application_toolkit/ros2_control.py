"""Robot-independent transport to standard ros2_control controllers.

The hardware supplies joint identity; clients do not infer a brand or joint count.
Importing this module neither imports ROS nor starts a node or hardware connection.
"""

import copy
import json
import math
import re
import threading
import time


def _driver_values_match(actual, requested):
    # Hardware status can cross a C++ JSON stream with fewer decimal digits
    # than the binary ROS parameter. Only tolerate serialization roundoff;
    # this is unrelated to position, velocity, or physical accuracy tolerances.
    return (
        isinstance(actual, (list, tuple))
        and len(actual) == len(requested)
        and all(
            type(a) in (float, int)
            and math.isfinite(a)
            and math.isfinite(b)
            and math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)
            for a, b in zip(actual, requested)
        )
    )


class Ros2ControlTransport:
    name = "ros2_control"

    def __init__(
        self,
        namespace,
        *,
        node_name="robot_interface",
        joint_names=None,
        trajectory_controller="joint_trajectory_controller",
        position_controller="forward_position_controller",
    ):
        if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", namespace):
            raise ValueError("Expected an absolute robot namespace")
        for controller in (trajectory_controller, position_controller):
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", controller):
                raise ValueError("Controller names must be relative node names")
        self.joint_names = tuple(joint_names or ())
        if self.joint_names and (
            len(set(self.joint_names)) != len(self.joint_names)
            or not all(isinstance(n, str) and n for n in self.joint_names)
        ):
            raise ValueError("Expected unique nonempty joint names")
        self.trajectory_controller = trajectory_controller
        self.position_controller = position_controller
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from controller_manager_msgs.srv import ListControllers, SwitchController
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from rclpy.action import ActionClient
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Float64MultiArray, String
        from std_srvs.srv import SetBool, Trigger
        from tf2_ros import TransformBroadcaster

        self.namespace = namespace
        self.context = Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(node_name, namespace=namespace, context=self.context)
        self.group = ReentrantCallbackGroup()
        self._data_lock = threading.Lock()
        self._data, self._received = {}, 0.0
        self._String, self._Array = String, Float64MultiArray
        self._Pose = PoseStamped
        self._Transform = TransformStamped
        self.tcp_tf = TransformBroadcaster(self.node)
        self._Switch, self._List = SwitchController, ListControllers
        self._Bool, self._Trigger, self._Action = SetBool, Trigger, FollowJointTrajectory
        self.node.create_subscription(
            String, "hardware/state", self._state, 1, callback_group=self.group
        )
        self.publisher = self.node.create_publisher(
            Float64MultiArray, position_controller + "/commands", 1
        )
        self.state_pub = self.node.create_publisher(String, "state", 1)
        self.pose_pub = self.node.create_publisher(PoseStamped, "tcp_pose", 1)
        self.switch_client = self.node.create_client(
            SwitchController, "controller_manager/switch_controller", callback_group=self.group
        )
        self.list_client = self.node.create_client(
            ListControllers, "controller_manager/list_controllers", callback_group=self.group
        )
        self.enable_client = self.node.create_client(
            SetBool, "hardware/enable", callback_group=self.group
        )
        self.freedrive_client = self.node.create_client(
            SetBool, "hardware/freedrive", callback_group=self.group
        )
        self.stop_client = self.node.create_client(
            Trigger, "hardware/stop", callback_group=self.group
        )
        self.watchdog_client = self.node.create_client(
            SetBool, "hardware/application_watchdog", callback_group=self.group
        )
        self.heartbeat_pub = self.node.create_publisher(String, "hardware/application_heartbeat", 1)
        self._watchdog_token = None
        self.action = ActionClient(
            self.node,
            FollowJointTrajectory,
            trajectory_controller + "/follow_joint_trajectory",
            callback_group=self.group,
        )
        self.executor = MultiThreadedExecutor(num_threads=4, context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(
            target=self.executor.spin, daemon=True, name="robot-ros2-services"
        )
        self.thread.start()

    def _state(self, msg):
        try:
            data = json.loads(msg.data)
            names = tuple(data["joint_names"])
            q = data["positions"]
            if (
                not names
                or not all(isinstance(n, str) and n for n in names)
                or len(set(names)) != len(names)
                or len(q) != len(names)
                or not all(type(v) in (float, int) and math.isfinite(v) for v in q)
            ):
                return
        except (ValueError, KeyError, TypeError):
            return
        with self._data_lock:
            if self.joint_names and names != self.joint_names:
                return  # A changed robot identity must not reinterpret a live command stream.
            self.joint_names = names
            self._data, self._received = data, time.monotonic()

    def read(self):
        with self._data_lock:
            data, received = copy.deepcopy(self._data), self._received
        if not data:
            return dict(
                positions=[0.0] * len(self.joint_names),
                velocities=[0.0] * len(self.joint_names),
                efforts=[0.0] * len(self.joint_names),
                joint_names=list(self.joint_names),
                connected=False,
                enabled=False,
                command_ready=False,
                feedback_age=None,
                errors=["Waiting for ros2_control hardware state"],
            )
        age = time.monotonic() - received + data.get("feedback_age", 0.0)
        data["feedback_age"] = age
        if age >= 0.2:
            data.update(connected=False, command_ready=False)
            data["errors"].append("ros2_control hardware feedback is stale")
        return data

    @staticmethod
    def wait(future, timeout=5.0):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            raise RuntimeError("ROS request timed out; result unknown, no automatic retry")
        return future.result()

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"ROS service unavailable: {client.srv_name}")
        return self.wait(client.call_async(request))

    def ready(self, timeout=30.0):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if self.read().get("connected") and self.list_client.service_is_ready():
                states = {
                    c.name: c.state
                    for c in self.call(self.list_client, self._List.Request()).controller
                }
                if all(
                    states.get(name) in ("inactive", "active")
                    for name in (self.trajectory_controller, self.position_controller)
                ):
                    return
            time.sleep(0.05)
        raise RuntimeError("ros2_control hardware/controllers did not become ready")

    def select(self, controller=None):
        states = {
            c.name: c.state for c in self.call(self.list_client, self._List.Request()).controller
        }
        motion = {self.trajectory_controller, self.position_controller}
        active = {name for name in motion if states.get(name) == "active"}
        wanted = {controller} if controller else set()
        if wanted - motion:
            raise ValueError("Select one of the configured motion controllers")
        if wanted == active:
            return
        if wanted - states.keys():
            raise RuntimeError("Requested standard controller is not loaded")
        request = self._Switch.Request()
        request.activate_controllers = sorted(wanted - active)
        request.deactivate_controllers = sorted(active - wanted)
        request.strictness = request.STRICT
        request.timeout.sec = 3
        if not self.call(self.switch_client, request).ok:
            if controller is None:
                # Hardware stop independently deactivates motion controllers.
                # It may finish after our list() but before this STRICT request.
                # Confirm the resulting state instead of replaying the switch
                # or reporting a stop failure after both controllers are idle.
                latest = self.call(self.list_client, self._List.Request()).controller
                if not any(c.name in motion and c.state == "active" for c in latest):
                    return
            raise RuntimeError("controller_manager rejected the controller switch")

    def set_enabled(self, enabled):
        self.select(None)
        # Hardware may be finishing its own physical-button stop transaction.
        until = time.monotonic() + 2.0
        while self.read().get("ros2_control", {}).get("stopping"):
            if time.monotonic() > until:
                raise RuntimeError("Hardware stop transaction has not completed")
            time.sleep(0.01)
        response = self.call(self.enable_client, self._Bool.Request(data=enabled))
        if not response.success:
            raise RuntimeError(response.message)
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            data = self.read()
            if data.get("enabled") == enabled and (not enabled or data.get("command_ready")):
                return
            time.sleep(0.01)
        raise RuntimeError(
            "Enable response received but fresh hardware confirmation did not arrive"
        )

    def watchdog(self, enabled):
        response = self.call(self.watchdog_client, self._Bool.Request(data=enabled))
        if not response.success:
            raise RuntimeError(response.message)
        self._watchdog_token = response.message if enabled else None

    def heartbeat(self):
        if self._watchdog_token is not None:
            self.heartbeat_pub.publish(self._String(data=self._watchdog_token))

    def set_freedrive(self, enabled):
        self.select(None)
        response = self.call(self.freedrive_client, self._Bool.Request(data=enabled))
        if not response.success:
            raise RuntimeError(response.message)
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            data = self.read()
            if data.get("connected") and data.get("freedrive", {}).get("active") == enabled:
                return
            time.sleep(0.01)
        raise RuntimeError(
            "Freedrive response received but fresh hardware confirmation did not arrive"
        )

    def hold(self):
        # Close the hardware gate first; the controller switch also aborts any
        # active standard action and clears the forward controller's old buffer.
        response = self.call(self.stop_client, self._Trigger.Request())
        if not response.success:
            raise RuntimeError(response.message)
        self.select(None)

    def position(self, q):
        if len(q) != len(self.joint_names) or not all(math.isfinite(float(v)) for v in q):
            raise ValueError("Position command must match all discovered robot joints")
        self.publisher.publish(self._Array(data=list(map(float, q))))

    def configure_driver_parameters(self, changes):
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter

        client = self.node.create_client(
            SetParametersAtomically, "hardware/set_parameters_atomically", callback_group=self.group
        )
        try:
            request = SetParametersAtomically.Request(
                parameters=[
                    Parameter(
                        key, Parameter.Type.DOUBLE_ARRAY, list(map(float, value))
                    ).to_parameter_msg()
                    for key, value in changes.items()
                ]
            )
            result = self.call(client, request).result
            if not result.successful:
                raise RuntimeError(result.reason)
            names = {
                "impedance.stiffness": "stiffness",
                "impedance.damping": "damping",
                "freedrive.damping": "freedrive_damping",
            }
            until = time.monotonic() + 2.0
            while time.monotonic() < until:
                data = self.read()
                if data.get("connected") and all(
                    _driver_values_match(data.get("impedance", {}).get(names[k]), v)
                    for k, v in changes.items()
                ):
                    return
                time.sleep(0.01)
            raise RuntimeError(
                "Parameter acknowledgement received but fresh hardware confirmation did not arrive"
            )
        finally:
            self.node.destroy_client(client)

    def publish_state(self, state):
        self.state_pub.publish(self._String(data=json.dumps(state, allow_nan=False)))
        if state.get("connected") and state.get("tcp_pose") is not None:
            pose = self._Pose()
            pose.header.stamp = self.node.get_clock().now().to_msg()
            pose.header.frame_id = self.namespace.strip("/") + "/base_link"
            tcp = state["tcp_pose"]
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(
                float, tcp["position"]
            )
            (
                pose.pose.orientation.x,
                pose.pose.orientation.y,
                pose.pose.orientation.z,
                pose.pose.orientation.w,
            ) = map(float, tcp["orientation"])
            self.pose_pub.publish(pose)
            frames = state.get("frames", {})
            tcp_config = frames.get("tcp")
            if tcp_config:
                transform = self._Transform()
                transform.header.stamp = pose.header.stamp
                prefix = self.namespace.strip("/") + "/"
                transform.header.frame_id = prefix + tcp_config["mount_frame"]
                transform.child_frame_id = prefix + "tcp"
                tool = frames["tool"]
                (
                    transform.transform.translation.x,
                    transform.transform.translation.y,
                    transform.transform.translation.z,
                ) = map(float, tool["position"])
                (
                    transform.transform.rotation.x,
                    transform.transform.rotation.y,
                    transform.transform.rotation.z,
                    transform.transform.rotation.w,
                ) = map(float, tool["orientation"])
                self.tcp_tf.sendTransform(transform)

    def trajectory(self, plan, tolerances, speed_tolerance, timeout, *, feedback_callback=None):
        from builtin_interfaces.msg import Duration
        from control_msgs.msg import JointTolerance
        from trajectory_msgs.msg import JointTrajectoryPoint

        if not self.action.wait_for_server(timeout_sec=2.0):
            raise RuntimeError("Standard FollowJointTrajectory action unavailable")
        goal = self._Action.Goal()
        goal.trajectory.joint_names = list(self.joint_names)
        if not self.joint_names:
            raise RuntimeError(
                "Fresh hardware joint identity required before trajectory submission"
            )
        for i, t in enumerate(plan.times):
            point = JointTrajectoryPoint()
            point.positions = plan.positions[i].astype(float).tolist()
            point.velocities = (
                [0.0] * len(self.joint_names)
                if plan.velocities is None
                else plan.velocities[i].astype(float).tolist()
            )
            accelerations = getattr(plan, "accelerations", None)
            if accelerations is not None:
                point.accelerations = accelerations[i].astype(float).tolist()
            elif plan.velocities is None:
                point.accelerations = [0.0] * len(
                    self.joint_names
                )  # Same quintic segments as the planner.
            ns = round(float(t) * 1e9)
            point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
            goal.trajectory.points.append(point)
        goal.goal_tolerance = [
            JointTolerance(name=name, position=float(tol), velocity=float(speed_tolerance))
            for name, tol in zip(goal.trajectory.joint_names, tolerances)
        ]
        ns = round(timeout * 1e9)
        goal.goal_time_tolerance = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
        handle = self.wait(self.action.send_goal_async(goal, feedback_callback=feedback_callback))
        if not handle.accepted:
            raise RuntimeError(f"{self.trajectory_controller} rejected the goal")
        return handle, handle.get_result_async()

    def close(self):
        self.executor.shutdown(timeout_sec=3.0)
        self.thread.join(timeout=3.0)
        self.action.destroy()
        self.node.destroy_node()
        if self.context.ok():
            self.context.shutdown()
