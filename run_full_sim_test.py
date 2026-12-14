#!/usr/bin/env python3
"""Single-file end-to-end simulation test suite for autonomous_drone_ws (V1-V6)."""

import os
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from sensor_msgs.msg import BatteryState, Image
from geometry_msgs.msg import Point, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from drone_interfaces.msg import (
    Detection,
    Detections,
    TrackedObjects,
    WorldObjects,
)


class SimTestHarness(Node):
    def __init__(self):
        super().__init__('sim_test_harness')
        self.det_pub = self.create_publisher(Detections, '/detections', 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery', 10)
        self.warn_pub = self.create_publisher(Bool, '/collision_warning', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.reset_observations()

        self.create_subscription(TrackedObjects, '/tracked_objects', self._cb_tracked, 10)
        self.create_subscription(TrackedObjects, '/tracked_objects_enriched', self._cb_enriched, 10)
        self.create_subscription(WorldObjects, '/world_model', self._cb_world, 10)
        self.create_subscription(OccupancyGrid, '/occupancy_grid', self._cb_occ, 10)
        self.create_subscription(OccupancyGrid, '/local_map', self._cb_local_map, 10)
        self.create_subscription(String, '/behavior_command', self._cb_behavior, 10)
        self.create_subscription(Point, '/avoidance_offset', self._cb_offset, 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self._cb_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)
        self.create_subscription(Image, '/camera/image_raw', self._cb_image, 10)

    def reset_observations(self):
        self.tracked = None
        self.enriched = None
        self.world = None
        self.occ = None
        self.local_map = None
        self.behavior = None
        self.avoid_offset = None
        self.last_cmd = None
        self.last_odom = None
        self.last_image = None

    def _cb_tracked(self, msg):
        if msg.objects:
            self.tracked = msg

    def _cb_enriched(self, msg):
        if msg.objects:
            self.enriched = msg

    def _cb_world(self, msg):
        if msg.objects:
            self.world = msg

    def _cb_occ(self, msg):
        if any(v > 0 for v in msg.data):
            self.occ = msg

    def _cb_local_map(self, msg):
        if any(v > 0 for v in msg.data):
            self.local_map = msg

    def _cb_behavior(self, msg):
        self.behavior = msg.data

    def _cb_offset(self, msg):
        self.avoid_offset = msg

    def _cb_cmd(self, msg):
        self.last_cmd = msg

    def _cb_odom(self, msg):
        self.last_odom = msg

    def _cb_image(self, msg):
        self.last_image = msg


def spin_for(node: Node, seconds: float):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def render_grid(occ: OccupancyGrid) -> str:
    w, h = occ.info.width, occ.info.height
    lines = []
    for y in range(h - 1, -1, -1):
        row = []
        for x in range(w):
            if x == w // 2 and y == h // 2:
                row.append('D')
            else:
                v = occ.data[y * w + x]
                row.append('!' if v >= 100 else ('X' if v > 0 else '.'))
        lines.append(' '.join(row))
    return '\n'.join(lines)


def stop_procs(procs):
    for p in procs:
        if p.poll() is None:
            p.terminate()
    for p in procs:
        try:
            p.wait(timeout=2)
        except subprocess.TimeoutExpired:
            p.kill()


def run_suite() -> int:
    rclpy.init()
    node = SimTestHarness()
    all_passed = True

    def check(name: str, cond: bool, detail: str = ''):
        nonlocal all_passed
        status = 'PASS' if cond else 'FAIL'
        if not cond:
            all_passed = False
        print(f'[{status}] {name}' + (f' ({detail})' if detail else ''))

    # Phase A: Full Stack + Object Pipeline + Map Visual + Complete Mission (Tests 1, 2, 3, 5)
    stack_procs = [
        subprocess.Popen(['ros2', 'run', 'tracking_pkg', 'tracker_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'state_estimator'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'distance_fusion_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'world_model_pkg', 'world_model_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'world_model_pkg', 'occupancy_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'local_map_builder'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'behavior_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'avoidance_planner'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'isdc_autonomy', 'mock_drone'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen([
            'ros2', 'run', 'isdc_autonomy', 'mission_controller',
            '--ros-args', '-p', 'max_speed:=8.0', '-p', 'hover_duration:=0.4',
        ], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True),
    ]

    bat = BatteryState()
    bat.percentage = 0.95

    try:
        spin_for(node, 1.5)
        for _ in range(15):
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)

        # Test 1: Object pipeline + Map Visual
        for _ in range(5):
            det_msg = Detections()
            det = Detection()
            det.label = 'person'
            det.confidence = 0.96
            det.x, det.y, det.width, det.height = 340, 100, 100, 250
            det_msg.detections.append(det)
            node.det_pub.publish(det_msg)
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)

        check('Test 1a: Tracker ID', node.tracked is not None, f'id={node.tracked.objects[0].track_id if node.tracked else None}')
        check('Test 1b: Distance Fusion', node.enriched is not None, f'dist={node.enriched.objects[0].estimated_distance if node.enriched else None}m')
        check('Test 1c: World Model', node.world is not None, f'count={len(node.world.objects) if node.world else 0}')
        check('Test 1d: Occupancy Grid (20x20)', node.occ is not None)
        check('Test 1e: Local Map (40x40)', node.local_map is not None)

        if node.occ:
            print('\n=== OCCUPANCY GRID (20x20: D=Drone, X=Occupied, !=High Threat, .=Free) ===')
            print(render_grid(node.occ))
            print()

        # Test 2: Obstacle Response
        w = Bool(data=True)
        for _ in range(5):
            node.warn_pub.publish(w)
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)
        check('Test 2: Obstacle Response', node.behavior in ('AVOID_LEFT', 'AVOID_RIGHT', 'CLIMB'), f'behavior={node.behavior}')

        # Test 3: Resume Mission
        w.data = False
        node.det_pub.publish(Detections())
        for _ in range(4):
            node.warn_pub.publish(w)
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)
        check('Test 3: Resume Mission', node.behavior == 'FOLLOW_MISSION', f'behavior={node.behavior}')

        # Wait for Test 5: Complete Mission (diagonal corners across 25x25m arena)
        for _ in range(150):
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)

    finally:
        mc_proc = stack_procs[-1]
        stop_procs(stack_procs)
        _, mc_err = mc_proc.communicate(timeout=2)

    check('Test 5: Complete Mission (Takeoff -> Waypoints -> RTL -> Land)', 'Landed! Mission Complete.' in mc_err)

    # Phase B: Battery Priority (Test 4)
    node.reset_observations()
    bat_procs = [
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'behavior_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'isdc_autonomy', 'mock_drone'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'isdc_autonomy', 'mission_controller'], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True),
    ]
    try:
        spin_for(node, 2.0)
        bat.percentage = 0.10
        w = Bool(data=True)
        for _ in range(12):
            node.warn_pub.publish(w)
            node.bat_pub.publish(bat)
            spin_for(node, 0.15)
        check('Test 4: Battery Priority (10% overrides obstacle)', node.behavior == 'LAND' and node.last_cmd is not None and node.last_cmd.twist.linear.z < -0.1)
    finally:
        stop_procs(bat_procs)

    # Phase C: Odometry Watchdog Failsafe (Test 6)
    node.reset_observations()
    wd_procs = [
        subprocess.Popen(['ros2', 'run', 'isdc_autonomy', 'mission_controller'], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True),
    ]
    try:
        spin_for(node, 1.0)
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.pose.pose.position.z = 2.0
        odom.pose.pose.orientation.w = 1.0
        for _ in range(10):
            odom.header.stamp = node.get_clock().now().to_msg()
            node.odom_pub.publish(odom)
            spin_for(node, 0.05)

        # Drop /odom and wait > 3.0s for FREEZE -> HOVER -> EMERGENCY_LAND
        spin_for(node, 3.6)
        check('Test 6: Odometry Watchdog (FREEZE -> HOVER -> EMERGENCY_LAND)', node.last_cmd is not None and node.last_cmd.twist.linear.z < -0.1)
    finally:
        mc_wd = wd_procs[0]
        stop_procs(wd_procs)
        _, wd_err = mc_wd.communicate(timeout=2)
        check('Test 6b: Watchdog Hover Log', 'Odometry stale. Hovering...' in wd_err)

    # Phase D: Gazebo Sim + ros_gz_bridge (Test 7)
    node.reset_observations()
    world_path = os.path.join(
        get_package_share_directory('isdc_autonomy'),
        'worlds',
        'mars_arena.sdf',
    )
    gz_procs = [
        subprocess.Popen(
            ['gz', 'sim', '-s', '-r', world_path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ),
        subprocess.Popen(
            [
                'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ),
    ]
    try:
        spin_for(node, 4.0)
        check('Test 7a: Gazebo Sim /odom bridged', node.last_odom is not None)
        check(
            'Test 7b: Gazebo Sim /camera/image_raw bridged',
            node.last_image is not None,
            f'{node.last_image.width}x{node.last_image.height}' if node.last_image else 'no image',
        )
    finally:
        stop_procs(gz_procs)

    node.destroy_node()
    rclpy.shutdown()
    print('\nALL TESTS PASSED' if all_passed else '\nSOME TESTS FAILED')
    return 0 if all_passed else 1


if __name__ == '__main__':
    sys.exit(run_suite())
