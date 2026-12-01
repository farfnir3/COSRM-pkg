"""ROS IO stays on its own thread; it never calls Tk widgets."""
import itertools
import json
import queue
import threading
import time

class RosTransport(threading.Thread):
    def __init__(self, events, ros_args=None):
        super().__init__(daemon=True)
        self.events = events
        self.commands = queue.PriorityQueue()
        self.counter = itertools.count()
        self.stop_event = threading.Event()
        self.ros_args = ros_args

    def send(self, kind, value):
        priority = 0 if kind == "control" and value[0] in (1, 2) else 1 if kind == "control" else 2
        self.commands.put((priority, next(self.counter), kind, value))

    def emit(self, kind, value):
        self.events.put((kind, value, time.monotonic()))

    def run(self):
        node = None
        context = None
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, DurabilityPolicy
            from std_msgs.msg import String, Float64MultiArray
            from motor_angle.msg import MotorState
            from motor_angle.srv import MotorAngle, ArmControl
            context = Context()
            rclpy.init(args=self.ros_args, context=context)
            node = Node("arm_gui", context=context)
            count_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(MotorState, "motor_state", lambda m: self.emit("feedback", (list(m.position), list(m.torque))), 10)
            node.create_subscription(String, "arm_control_state", lambda m: self.emit("control", json.loads(m.data)), count_qos)
            node.create_subscription(Float64MultiArray, "arm_link_stats", lambda m: self.emit("stats", list(m.data)), 1)
            angle_client = node.create_client(MotorAngle, "/motor_angle_set")
            control_client = node.create_client(ArmControl, "/arm_control")
            pending = []
            last_ready = 0.0
            while not self.stop_event.is_set() and context.ok():
                now = time.monotonic()
                if now-last_ready >= 0.5:
                    self.emit("services", (angle_client.service_is_ready(), control_client.service_is_ready()))
                    last_ready = now
                try:
                    _, _, kind, value = self.commands.get_nowait()
                except queue.Empty:
                    kind = None
                if kind:
                    if kind == "control" and value[0] in (1, 2):
                        # Remove local queued movements and ignore obsolete service replies.
                        retained = []
                        while True:
                            try:
                                item = self.commands.get_nowait()
                            except queue.Empty:
                                break
                            if item[2] == "control" and item[3][0] in (1, 2): retained.append(item)
                        for item in retained: self.commands.put(item)
                        for client, future, _, _ in pending: client.remove_pending_request(future)
                        pending.clear()
                    client = control_client if kind == "control" else angle_client
                    if not client.service_is_ready():
                        self.emit("result", (kind, False, "服务未连接，指令没有发出"))
                    elif kind == "angles" and any(x[2] == "angles" for x in pending):
                        self.emit("result", (kind, False, "上一条位置指令仍在等待响应"))
                    else:
                        req = ArmControl.Request() if kind == "control" else MotorAngle.Request()
                        if kind == "control": req.action, req.motor_count = value
                        else: req.motor_angles = value
                        future = client.call_async(req)
                        pending.append((client, future, kind, now))
                rclpy.spin_once(node, timeout_sec=0.005)
                for item in pending[:]:
                    client, future, kind, started = item
                    if future.done():
                        try:
                            response = future.result()
                            ok = response.accepted if kind == "control" else response.sum >= 0
                            message = "请求已提交，等待下位机确认" if kind == "control" else "位置指令已写出（不代表已到位）"
                            self.emit("result", (kind, ok, message if ok else "后台拒绝指令：检查锁定、数量与连接状态"))
                        except Exception as error:
                            self.emit("result", (kind, False, str(error)))
                        pending.remove(item)
                    elif now-started > 3.0:
                        client.remove_pending_request(future)
                        pending.remove(item)
                        self.emit("result", (kind, False, "服务响应超时；不自动重发运动指令"))
            for client, future, _, _ in pending: client.remove_pending_request(future)
        except Exception as error:
            self.emit("fatal", str(error))
        finally:
            if node is not None: node.destroy_node()
            if context is not None and context.ok(): context.shutdown()
