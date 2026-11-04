#!/usr/bin/env python3
"""SITL: up 5 m, hover 5 s, forward 2.5 m, right 1.5 m, land."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool, CommandTOL, StreamRate
from pilot_takeover import PilotTakeover, PilotTakeoverGuard


def waypoints(origin, yaw):
    x, y, z = origin
    hover = (x, y, z + 5.0)
    forward = (
        x + 2.5 * math.cos(yaw),
        y + 2.5 * math.sin(yaw),
        z + 5.0,
    )
    right = (
        forward[0] + 1.5 * math.sin(yaw),
        forward[1] - 1.5 * math.cos(yaw),
        z + 5.0,
    )
    return hover, forward, right


class Mission(Node):
    def __init__(self):
        super().__init__("up_forward_right_land")
        self.guard = PilotTakeoverGuard(self)
        self.state = self.position = self.relative_alt = self.yaw = None
        self.position_time = self.alt_time = self.yaw_time = 0.0
        self.target = None
        self.heading = 0.0
        self.require_armed = False

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.subscriptions_keep = [
            self.create_subscription(
                State, "/mavros/state", self.on_state, qos),
            self.create_subscription(
                PoseStamped, "/mavros/local_position/pose",
                self.on_pose, qos),
            self.create_subscription(
                Float64, "/mavros/global_position/rel_alt",
                self.on_alt, qos),
            self.create_subscription(
                Imu, "/mavros/imu/data", self.on_imu, qos),
        ]
        self.publisher = self.create_publisher(
            PoseStamped, "/mavros/setpoint_position/local", 1)
        self.mode_client = self.create_client(
            SetMode, "/mavros/set_mode")
        self.arm_client = self.create_client(
            CommandBool, "/mavros/cmd/arming")
        self.takeoff_client = self.create_client(
            CommandTOL, "/mavros/cmd/takeoff")
        self.stream_client = self.create_client(
            StreamRate, "/mavros/set_stream_rate")
        self.timer = self.create_timer(0.05, self.publish_target)

    def on_state(self, msg):
        self.state = msg
        self.guard.observe_state(msg)

    def on_pose(self, msg):
        p = msg.pose.position
        if all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.position = (p.x, p.y, p.z)
            self.position_time = time.monotonic()

    def on_alt(self, msg):
        if math.isfinite(msg.data):
            self.relative_alt = msg.data
            self.alt_time = time.monotonic()

    def on_imu(self, msg):
        if msg.orientation_covariance[0] < 0:
            return
        q = msg.orientation
        values = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values):
            return
        norm = math.sqrt(sum(v * v for v in values))
        if norm < 0.5:
            return
        x, y, z, w = (v / norm for v in values)
        self.yaw = math.atan2(
            2 * (w * z + x * y),
            1 - 2 * (y * y + z * z),
        )
        self.yaw_time = time.monotonic()

    def telemetry_ready(self):
        now = time.monotonic()
        return (
            self.position is not None
            and self.relative_alt is not None
            and self.yaw is not None
            and all(
                now - stamp < 3.0
                for stamp in (
                    self.position_time, self.alt_time, self.yaw_time)
            )
        )

    def check(self, telemetry=False):
        self.guard.check()
        if self.require_armed and (
            self.state is None or not self.state.armed
        ):
            raise RuntimeError(
                "Vehicle disarmed before the landing phase")
        if telemetry and not self.telemetry_ready():
            raise RuntimeError(
                "Fresh position, altitude or attitude telemetry was lost")

    def wait_for(self, condition, timeout, description, telemetry=False):
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            self.check(telemetry)
            if condition():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(description)
        raise RuntimeError("ROS stopped")

    def call(self, client, request):
        self.wait_for(
            client.service_is_ready, 10.0,
            f"Service unavailable: {client.srv_name}",
        )
        self.check()
        future = client.call_async(request)
        self.wait_for(
            future.done, 20.0,
            f"Service timeout: {client.srv_name}",
        )
        result = future.result()
        if result is None:
            raise RuntimeError(f"No response: {client.srv_name}")
        return result

    def publish_target(self):
        if self.target is None:
            return
        self.check(telemetry=True)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        (
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ) = self.target
        msg.pose.orientation.z = math.sin(self.heading / 2)
        msg.pose.orientation.w = math.cos(self.heading / 2)
        self.publisher.publish(msg)

    def go_to(self, target, description):
        self.check(telemetry=True)
        self.target = target
        print(description, flush=True)
        settled_since = None

        def reached():
            nonlocal settled_since
            x, y, z = self.position
            horizontal = math.hypot(x - target[0], y - target[1])
            if horizontal <= 0.15 and abs(z - target[2]) <= 0.20:
                if settled_since is None:
                    settled_since = time.monotonic()
                return time.monotonic() - settled_since >= 1.0
            settled_since = None
            return False

        self.wait_for(
            reached, 45.0,
            f"Target not reached: {description}",
            telemetry=True,
        )

    def land(self):
        self.guard.expect_land()
        self.target = None
        self.require_armed = False
        result = self.call(
            self.mode_client,
            SetMode.Request(base_mode=0, custom_mode="LAND"),
        )
        if not result.mode_sent:
            raise RuntimeError("LAND request was not sent")
        self.wait_for(
            lambda: self.state.mode == "LAND",
            10.0, "LAND mode was not confirmed",
        )
        self.wait_for(
            lambda: not self.state.armed,
            120.0, "Landing/disarming was not confirmed",
        )

    def run(self):
        print("Waiting for SITL connection...", flush=True)
        self.wait_for(
            lambda: self.state is not None and self.state.connected,
            45.0, "No autopilot connection",
        )
        if self.state.armed:
            raise RuntimeError("Start this mission while disarmed")

        for stream in (6, 10, 3):
            self.call(
                self.stream_client,
                StreamRate.Request(
                    stream_id=stream, message_rate=10, on_off=True),
            )

        print(
            "Waiting for local position, altitude and attitude...",
            flush=True,
        )
        self.wait_for(
            self.telemetry_ready, 45.0,
            "Flight telemetry unavailable",
        )
        self.wait_for(
            lambda: self.publisher.get_subscription_count() > 0,
            15.0, "Enable the MAVROS setpoint_position plugin",
        )
        print(
            "Select 1: GUIDED; release/reset motor stop in drone-rc.",
            flush=True,
        )
        self.wait_for(
            self.guard.ready, 60.0,
            "GUIDED/RC/stop readiness missing",
        )

        if self.state.armed or abs(self.relative_alt) > 0.5:
            raise RuntimeError("Start disarmed on the ground")
        self.check(telemetry=True)
        self.guard.begin()

        self.heading = self.yaw
        hover, forward, right = waypoints(self.position, self.heading)
        takeoff_alt = self.relative_alt + 5.0

        print("Arming...", flush=True)
        result = self.call(
            self.arm_client, CommandBool.Request(value=True))
        if not result.success:
            raise RuntimeError(f"Arming rejected: {result}")
        self.wait_for(
            lambda: self.state.armed, 10.0,
            "Arming not confirmed",
        )
        self.require_armed = True

        print("Taking off 5 metres...", flush=True)
        result = self.call(
            self.takeoff_client,
            CommandTOL.Request(
                min_pitch=0.0,
                yaw=math.nan,
                latitude=0.0,
                longitude=0.0,
                altitude=takeoff_alt,
            ),
        )
        if not result.success:
            raise RuntimeError(f"Takeoff rejected: {result}")

        self.wait_for(
            lambda: abs(self.relative_alt - takeoff_alt) <= 0.25,
            60.0, "Takeoff height not reached",
            telemetry=True,
        )
        self.go_to(hover, "Settling at 5 metres...")

        print("Hovering for 5 seconds...", flush=True)
        end = time.monotonic() + 5.0
        self.wait_for(
            lambda: time.monotonic() >= end,
            8.0, "Hover timed out",
            telemetry=True,
        )

        self.go_to(forward, "Moving 2.5 metres forward...")
        self.go_to(right, "Moving 1.5 metres right...")

        print("Landing...", flush=True)
        self.land()
        print("Finished: landed and disarmed.", flush=True)


def main():
    rclpy.init()
    mission = Mission()
    try:
        mission.run()
        return 0
    except PilotTakeover as error:
        mission.target = None
        print(
            f"Pilot/stop intervention: {error}. Mission cancelled.",
            flush=True,
        )
        return 0
    except (Exception, KeyboardInterrupt) as error:
        mission.target = None
        print(f"Mission stopped: {error}", flush=True)
        if (
            rclpy.ok()
            and mission.guard.enabled
            and mission.state is not None
            and mission.state.armed
        ):
            try:
                mission.guard.check()
                print("Requesting fallback LAND...", flush=True)
                mission.land()
            except (Exception, KeyboardInterrupt) as landing_error:
                print(
                    f"Fallback skipped or failed: {landing_error}",
                    flush=True,
                )
        return 1
    finally:
        mission.target = None
        mission.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
