#!/usr/bin/env python3
import argparse
import math
import time

import rclpy
from mavros_msgs.msg import RCIn, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64


class PilotTakeover(Exception):
    pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("hover_seconds", type=float, nargs="?", default=5.0)
    parser.add_argument("--check-only", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.hover_seconds) or args.hover_seconds < 0:
        parser.error("hover seconds must be finite and non-negative")

    rclpy.init()
    node = rclpy.create_node("takeoff_hover_land_real")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    state = None
    altitude = None
    channels = []
    state_time = rc_time = altitude_time = 0.0
    active = False
    landing = False
    takeover = None
    arm_requested = False

    def receive_state(msg):
        nonlocal state, state_time, takeover
        state, state_time = msg, time.monotonic()
        allowed = {"GUIDED", "LAND"} if landing else {"GUIDED"}
        if active and msg.connected and msg.mode not in allowed:
            takeover = takeover or f"Pixhawk switched to {msg.mode}"

    def receive_rc(msg):
        nonlocal channels, rc_time, takeover
        channels, rc_time = msg.channels, time.monotonic()
        if active and not switches_ready():
            takeover = takeover or "CH5 moved out of GUIDED or CH6 stop is active"

    def receive_altitude(msg):
        nonlocal altitude, altitude_time
        if math.isfinite(msg.data):
            altitude, altitude_time = msg.data, time.monotonic()

    def switches_ready():
        return (
            len(channels) >= 6
            and 1621 <= channels[4] <= 1749
            and 900 <= channels[5] <= 1200
        )

    def link_ready():
        now = time.monotonic()
        return (
            state is not None and state.connected and now - state_time < 3.0
            and now - rc_time < 1.5
        )

    def guard():
        if takeover:
            raise PilotTakeover(takeover)
        if active and not link_ready():
            raise RuntimeError("State or RC telemetry went stale")

    def wait_for(condition, seconds, description):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            guard()
            if condition():
                return
        raise RuntimeError(description)

    def call(client, request):
        wait_for(client.service_is_ready, 5, f"Service unavailable: {client.srv_name}")
        future = client.call_async(request)
        wait_for(future.done, 8, f"No response: {client.srv_name}")
        return future.result()

    def altitude_ready():
        return altitude is not None and time.monotonic() - altitude_time < 3.0

    def request_land():
        nonlocal landing
        landing = True
        response = call(mode, SetMode.Request(base_mode=0, custom_mode="LAND"))
        if not response.mode_sent:
            raise RuntimeError("MAVROS did not send the LAND request")
        wait_for(lambda: state.mode == "LAND", 10, "Pixhawk did not confirm LAND")

    node.create_subscription(State, "/mavros/state", receive_state, qos)
    node.create_subscription(RCIn, "/mavros/rc/in", receive_rc, qos)
    node.create_subscription(
        Float64, "/mavros/global_position/rel_alt", receive_altitude, qos
    )
    arm = node.create_client(CommandBool, "/mavros/cmd/arming")
    takeoff = node.create_client(CommandTOL, "/mavros/cmd/takeoff")
    mode = node.create_client(SetMode, "/mavros/set_mode")
    stream = node.create_client(StreamRate, "/mavros/set_stream_rate")

    try:
        wait_for(lambda: state is not None and state.connected, 10, "No Pixhawk connection")
        if state.armed:
            raise RuntimeError("Start with the Pixhawk disarmed")
        for stream_id, rate in ((3, 10), (6, 5)):
            call(stream, StreamRate.Request(
                stream_id=stream_id, message_rate=rate, on_off=True
            ))
        wait_for(
            lambda: (
                link_ready() and altitude_ready() and not state.armed
                and state.mode == "GUIDED" and switches_ready()
            ),
            15, "Expected fresh telemetry, disarmed GUIDED, CH5 slot 5, and CH6 released",
        )
        print(f"Ready: GUIDED, CH5={channels[4]}, CH6={channels[5]}", flush=True)
        if args.check_only:
            return 0

        active = True
        arm_requested = True
        arm_response = call(arm, CommandBool.Request(value=True))
        if not arm_response.success:
            raise RuntimeError(f"GUIDED arm request failed: {arm_response}")
        wait_for(lambda: state.armed, 8, "Arming was not confirmed")
        print("Taking off to 5 m", flush=True)
        if not call(takeoff, CommandTOL.Request(altitude=2.0)).success:
            raise RuntimeError("Pixhawk rejected takeoff")

        def reached_altitude():
            if not state.armed or not altitude_ready():
                raise RuntimeError("Aircraft disarmed or altitude telemetry went stale")
            return altitude >= 1.7

        wait_for(reached_altitude, 45, "Target altitude was not reached")
        print(f"Hovering for {args.hover_seconds:g} seconds", flush=True)
        hover_end = time.monotonic() + args.hover_seconds

        def hover_complete():
            if not state.armed or not altitude_ready():
                raise RuntimeError("Aircraft disarmed or altitude telemetry went stale")
            return time.monotonic() >= hover_end

        wait_for(hover_complete, args.hover_seconds + 1, "Hover timer expired")
        request_land()
        wait_for(lambda: not state.armed, 90, "Disarming after LAND was not confirmed")
        print("LAND confirmed; Pixhawk disarmed.", flush=True)
        return 0
    except PilotTakeover as exc:
        print(f"Autonomy cancelled: {exc}", flush=True)
        return 1
    except (Exception, KeyboardInterrupt) as exc:
        print(f"Stopped: {exc}", flush=True)
        if arm_requested and rclpy.ok() and link_ready() and state.armed:
            try:
                guard()
                if state.mode == "GUIDED" and switches_ready():
                    request_land()
                    print("Fallback LAND confirmed.", flush=True)
            except Exception as land_error:
                print(f"Fallback LAND unconfirmed: {land_error}", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
