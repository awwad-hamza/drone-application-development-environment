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