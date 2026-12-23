#!/usr/bin/env python3
"""X650 / ArduCopter / ROS 2 MAVROS. Default is a non-arming preflight.
--execute explicitly requests flight. Optional positional argument: hover seconds.
Requires standard MAVROS local ENU pose with valid attitude, LOCAL_NED plugin
configuration, and the physical CH5/CH6 mapping from takeoff_land_real.py.
Test in isolated SITL first. Verify onboard failsafes, pilot takeover and
pre-arm checks. Use an open flight area with ample clearance for drift.
Stopping setpoints does not revoke a position target already sent to the FCU.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import RCIn, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64

HEIGHT, FORWARD, RIGHT = 2.0, 1.5, 0.8  # metres
XY_TOL, Z_TOL = 0.15, 0.20
clock = time.monotonic


class PilotTakeover(Exception):
    pass


def waypoints(origin, yaw):
    """ENU yaw is counterclockwise from east. Body right is yaw minus 90°."""
    x, y, z = origin
    c, s = math.cos(yaw), math.sin(yaw)
    hover = (x, y, z + HEIGHT)
    forward = (x + FORWARD*c, y + FORWARD*s, hover[2])
    right = (forward[0] + RIGHT*s, forward[1] - RIGHT*c, hover[2])
    return hover, forward, right


class Mission:
    def __init__(self, node):
        self.node = node
        self.state = self.xyz = self.alt = self.yaw = None
        self.channels = ()
        self.times = {}
        self.active = self.landing = self.in_flight = False
        self.arm_requested = False
        self.takeover = None
        self.pose_seq = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for typ, path, callback in (
            (State, 'state', self.on_state), (RCIn, 'rc/in', self.on_rc),
            (PoseStamped, 'local_position/pose', self.on_pose),
            (Float64, 'global_position/rel_alt', self.on_alt),
        ):
            node.create_subscription(typ, '/mavros/' + path, callback, qos)
        self.pub = node.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 1)
        self.arm = node.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff = node.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.mode = node.create_client(SetMode, '/mavros/set_mode')
        self.stream = node.create_client(StreamRate, '/mavros/set_stream_rate')

    def on_state(self, msg):
        self.state = msg
        self.times['state'] = clock()
        if self.active and msg.connected and msg.mode != 'GUIDED':
            if not (self.landing and msg.mode == 'LAND'):
                self.takeover = self.takeover or f'Pixhawk switched to {msg.mode}'

    def on_rc(self, msg):
        self.channels = msg.channels
        self.times['rc'] = clock()
        if self.active and not self.switches_ready():
            self.takeover = self.takeover or 'CH5 left slot 5 or CH6 stop active'

    def on_alt(self, msg):
        self.alt = msg.data if math.isfinite(msg.data) else None
        self.times['alt'] = clock()

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.xyz = self.yaw = None
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not (0.95 <= norm <= 1.05 and all(map(math.isfinite, (p.x, p.y, p.z)))):
            return
        x, y, z, w = (v/norm for v in (q.x, q.y, q.z, q.w))
        self.yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        self.xyz = (p.x, p.y, p.z)
        self.pose_seq += 1
        self.times['pose'] = clock()

    def switches_ready(self):
        ch = self.channels
        return len(ch) >= 6 and 1621 <= ch[4] <= 1749 and 900 <= ch[5] <= 1200

    def fresh(self, key, seconds):
        return key in self.times and clock() - self.times[key] < seconds

    def link(self):
        return (self.state is not None and self.state.connected
                and self.fresh('state', 3) and self.fresh('rc', 1.5))

    def navigation(self):
        return (self.xyz is not None and self.alt is not None
                and self.fresh('pose', 1) and self.fresh('alt', 3)
                and self.pub.get_subscription_count() > 0)

    def ready(self):
        return (self.link() and self.switches_ready() and self.navigation()
                and self.state.mode == 'GUIDED' and not self.state.armed
                and abs(self.alt) <= 0.5)

    def guard(self):
        if self.takeover:
            raise PilotTakeover(self.takeover)
        if not self.active:
            return
        if not self.link():
            raise RuntimeError('State or RC stale / disconnected')
        if self.landing:
            return
        if self.in_flight and not self.state.armed:
            raise RuntimeError('Unexpected disarm')
        if not self.navigation():
            raise RuntimeError('Invalid/stale pose or altitude, or lost setpoint subscriber')

    def wait(self, condition, seconds, reason):
        deadline = clock() + seconds
        while rclpy.ok() and clock() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.025)
            self.guard()
            if rclpy.ok() and condition():
                return
        raise RuntimeError(reason)

    def call(self, client, request):
        self.wait(client.service_is_ready, 5, f'Service unavailable: {client.srv_name}')
        self.guard()
        if client is self.arm:
            if not self.ready():
                raise RuntimeError('Preflight changed before arm')
            self.arm_requested = True
        if client is self.mode and (not self.state.armed or self.state.mode != 'GUIDED'):
            raise RuntimeError('No longer armed in GUIDED')
        future = client.call_async(request)
        self.wait(future.done, 8, f'No response: {client.srv_name}')
        result = future.result()
        if result is None or not getattr(result, 'success', True):
            raise RuntimeError(f'{client.srv_name} failed: {result}')
        return result

    def hold(self, target, duration, label):
        print(f'{label} | local ENU {target}', flush=True)
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = target
        msg.pose.orientation.z = math.sin(self.heading / 2)
        msg.pose.orientation.w = math.cos(self.heading / 2)
        next_send = 0.0
        last_seq = self.pose_seq
        settled = None

        def update():
            nonlocal next_send, last_seq, settled
            now = clock()
            if now >= next_send:
                msg.header.stamp = self.node.get_clock().now().to_msg()
                self.pub.publish(msg)
                next_send = now + 0.05
            if last_seq == self.pose_seq:
                return False
            last_seq = self.pose_seq
            x, y, z = self.xyz
            if (math.hypot(x-target[0], y-target[1]) > XY_TOL
                    or abs(z-target[2]) > Z_TOL or abs(self.alt-HEIGHT) > 0.3):
                settled = None
                return False
            if settled is None:
                settled = now
            return now - settled >= duration

        self.wait(update, 45 + duration, f'{label} did not settle')

    def land(self):
        self.landing = True
        result = self.call(self.mode, SetMode.Request(base_mode=0, custom_mode='LAND'))
        if not result.mode_sent:
            raise RuntimeError('LAND request not sent')
        self.wait(lambda: self.state.mode == 'LAND', 10, 'LAND not confirmed')
        print('LAND confirmed. Waiting for disarm.', flush=True)
        self.wait(lambda: not self.state.armed, 90, 'Disarm not confirmed')
        print('Pixhawk disarmed.', flush=True)

    def run(self, args):
        self.wait(lambda: self.state is not None and self.state.connected, 10, 'No Pixhawk')
        if self.state.armed:
            raise RuntimeError('Start disarmed')
        for stream_id, rate in ((3, 10), (6, 5), (10, 10)):
            self.call(self.stream, StreamRate.Request(
                stream_id=stream_id, message_rate=rate, on_off=True))
        self.wait(self.ready, 15, 'Need disarmed GUIDED, CH5 slot 5, CH6 released, '
                  'fresh RC, pose, near-zero relative altitude and setpoint subscriber')
        print(f'CH5={self.channels[4]}, CH6={self.channels[5]}, alt={self.alt:.2f} m, '
              f'ENU yaw={math.degrees(self.yaw):.1f}°', flush=True)
        if not args.execute:
            print('Check only. No arming, flight commands or setpoints sent.')
            return
        self.active = True
        self.call(self.arm, CommandBool.Request(value=True))
        self.wait(lambda: self.state.armed, 8, 'Arm not confirmed')
        self.in_flight = True
        # Capture a new ground pose after arming in case home was reset.
        seq = self.pose_seq
        self.wait(lambda: self.pose_seq > seq and abs(self.alt) <= 0.5,
                  2, 'No fresh ground pose after arm')
        self.heading = self.yaw
        hover, forward, right = waypoints(self.xyz, self.heading)
        print(f'Taking off to {HEIGHT:g} m', flush=True)
        self.call(self.takeoff, CommandTOL.Request(altitude=HEIGHT, yaw=math.nan))
        self.wait(lambda: abs(self.alt-HEIGHT) <= 0.3 and abs(self.xyz[2]-hover[2]) <= 0.3,
                  45, 'Takeoff height not reached')
        self.hold(hover, 1 + args.hover_seconds, f'Settle 1 s then hover {args.hover_seconds:g} s')
        self.hold(forward, 1, f'Forward {FORWARD:g} m')
        self.hold(right, 1, f'Right {RIGHT:g} m')
        self.land()

    def fallback(self):
        if (self.arm_requested and not self.takeover and rclpy.ok() and self.link()
                and self.state.armed and self.switches_ready() and self.state.mode == 'GUIDED'):
            print('Requesting fallback LAND', flush=True)
            self.land()
        elif self.arm_requested:
            print('No fallback command sent. Pilot must verify vehicle state.', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('hover_seconds', type=float, nargs='?', default=5.0)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check-only', action='store_true', help='Preflight only (default)')
    group.add_argument('--execute', action='store_true', help='Arm and fly the physical drone')
    args = parser.parse_args()
    if not math.isfinite(args.hover_seconds) or args.hover_seconds < 0:
        parser.error('Hover duration must be finite and non-negative')
    # Let Python raise KeyboardInterrupt while ROS is still available for LAND.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('flight_pattern_real')
    mission = Mission(node)
    try:
        mission.run(args)
        return 0
    except PilotTakeover as exc:
        print(f'Autonomy cancelled: {exc}. Pilot verify control.', flush=True)
    except (Exception, KeyboardInterrupt) as exc:
        print(f'Stopped: {exc or type(exc).__name__}', flush=True)
        try:
            mission.fallback()
        except (Exception, KeyboardInterrupt) as error:
            print(f'Fallback LAND unconfirmed: {error}. Pilot verify control.', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 1


if __name__ == '__main__':
    raise SystemExit(main())