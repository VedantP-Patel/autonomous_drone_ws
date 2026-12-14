#!/usr/bin/env python3
"""Single-file end-to-end simulation & dual-autopilot HAL verification suite for autonomous_drone_ws."""

import math
import os
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from std_msgs.msg import Bool, String
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, Image, Imu, LaserScan
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PointStamped
from mavros_msgs.msg import ExtendedState
from drone_interfaces.msg import (
    Detection,
    Detections,
    FlowStatus,
    MonoScan,
    TrackedObjects,
    WorldObjects,
)


def make_bgr_image_msg(node: Node, frame: np.ndarray, frame_id: str) -> Image:
    msg = Image()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id
    msg.height, msg.width = frame.shape[:2]
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = frame.tobytes()
    return msg


class SimTestHarness(Node):
    def __init__(self):
        super().__init__('sim_test_harness')
        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value

        self.det_pub = self.create_publisher(Detections, '/detections', 10)
        self.mono_scan_pub = self.create_publisher(MonoScan, '/mono_scan', 10)
        self.occ_pub = self.create_publisher(OccupancyGrid, '/occupancy_grid', 10)
        self.wp_pub = self.create_publisher(Point, '/mission_waypoint', 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery', 10)
        self.warn_pub = self.create_publisher(Bool, '/collision_warning', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.front_img_pub = self.create_publisher(Image, '/camera/front/image_raw', sensor_qos)
        self.down_img_pub = self.create_publisher(Image, '/camera/downward/image_raw', sensor_qos)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.vis_odom_pub = self.create_publisher(Odometry, '/visual_odom', 10)
        self.mav_odom_pub = self.create_publisher(Odometry, '/mavros/local_position/odom', sensor_qos)
        self.mav_ext_pub = self.create_publisher(ExtendedState, '/mavros/extended_state', 10)

        self.reset_observations()

        self.create_subscription(TrackedObjects, '/tracked_objects', self._cb_tracked, 10)
        self.create_subscription(TrackedObjects, '/tracked_objects_enriched', self._cb_enriched, 10)
        self.create_subscription(WorldObjects, '/world_model', self._cb_world, 10)
        self.create_subscription(OccupancyGrid, '/occupancy_grid', self._cb_occ, 10)
        self.create_subscription(OccupancyGrid, '/occupancy_grid', self._cb_occ_raw, 10)
        self.create_subscription(OccupancyGrid, '/local_map', self._cb_local_map, 10)
        self.create_subscription(Path, '/planned_path', self._cb_path, 10)
        self.create_subscription(FlowStatus, '/flow_status', self._cb_flow, 10)
        self.create_subscription(PointStamped, '/landing_target', self._cb_landing_target, 10)
        self.create_subscription(String, '/behavior_command', self._cb_behavior, 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self._cb_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)
        self.create_subscription(Imu, '/imu/data', self._cb_imu, sensor_qos)
        self.create_subscription(Clock, '/clock', self._cb_clock, 10)
        self.create_subscription(Image, '/camera/front/image_raw', self._cb_front_img, sensor_qos)
        self.create_subscription(Image, '/camera/downward/image_raw', self._cb_down_img, sensor_qos)
        self.create_subscription(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', self._cb_mav_vel, 10)
        self.create_subscription(PoseStamped, '/mavros/vision_pose/pose', self._cb_mav_vp, 10)
        self.create_subscription(LaserScan, '/mavros/obstacle/send', self._cb_mav_obs, 10)
        self.create_subscription(Bool, '/land_detected', self._cb_land_det, 10)

    def reset_observations(self):
        self.tracked = None
        self.enriched = None
        self.world = None
        self.occ = None
        self.occ_raw = None
        self.local_map = None
        self.planned_path = None
        self.flow_status = None
        self.landing_target = None
        self.behavior = None
        self.last_cmd = None
        self.last_odom = None
        self.last_imu = None
        self.last_clock = None
        self.last_front_img = None
        self.last_down_img = None
        self.mav_vel = None
        self.mav_vp = None
        self.mav_obs = None
        self.land_detected = None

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

    def _cb_occ_raw(self, msg):
        self.occ_raw = msg

    def _cb_local_map(self, msg):
        if any(v > 0 for v in msg.data):
            self.local_map = msg

    def _cb_path(self, msg):
        if msg.poses:
            self.planned_path = msg

    def _cb_flow(self, msg):
        self.flow_status = msg

    def _cb_landing_target(self, msg):
        self.landing_target = msg

    def _cb_behavior(self, msg):
        self.behavior = msg.data

    def _cb_cmd(self, msg):
        self.last_cmd = msg

    def _cb_odom(self, msg):
        self.last_odom = msg

    def _cb_imu(self, msg):
        self.last_imu = msg

    def _cb_clock(self, msg):
        self.last_clock = msg

    def _cb_front_img(self, msg):
        self.last_front_img = msg

    def _cb_down_img(self, msg):
        self.last_down_img = msg

    def _cb_mav_vel(self, msg):
        self.mav_vel = msg

    def _cb_mav_vp(self, msg):
        self.mav_vp = msg

    def _cb_mav_obs(self, msg):
        self.mav_obs = msg

    def _cb_land_det(self, msg):
        self.land_detected = msg.data


def spin_for(node: Node, seconds: float):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def wait_for_subs(node: Node, pubs, timeout: float = 4.0):
    end = time.time() + timeout
    while time.time() < end:
        if all(p.get_subscription_count() >= 1 for p in pubs):
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return False


def render_downsampled_grid(occ: OccupancyGrid, step: int = 6) -> str:
    w, h = occ.info.width, occ.info.height
    lines = []
    for y in range(h - 1, -1, -step):
        row = []
        for x in range(0, w, step):
            if abs(x - w // 2) < step and abs(y - h // 2) < step:
                row.append('D')
            else:
                v = occ.data[y * w + x]
                row.append('!' if v >= 95 else ('X' if v > 0 else '.'))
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

    # Phase A: Full Stack + Dual-Monocular Flow/ArUco + A* Detour + Complete Mission
    stack_procs = [
        subprocess.Popen(['ros2', 'run', 'vision_pkg', 'front_flow_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'vision_pkg', 'downward_vision_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'tracking_pkg', 'tracker_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'state_estimator'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'distance_fusion_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'world_model_pkg', 'world_model_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'world_model_pkg', 'occupancy_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'local_map_builder'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'behavior_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'avoidance_planner'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'path_planner'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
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

        # Test 1a-1e: Inject a centered person in front of drone (~2m ahead at height=250)
        for _ in range(5):
            det_msg = Detections()
            det = Detection()
            det.label = 'person'
            det.confidence = 0.96
            det.x, det.y, det.width, det.height = 270, 100, 100, 250
            det.center_x, det.center_y = 320.0, 225.0
            det.stamp = node.get_clock().now().to_msg()
            det_msg.detections.append(det)
            node.det_pub.publish(det_msg)
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)

        check('Test 1a: Tracker ID', node.tracked is not None, f'id={node.tracked.objects[0].track_id if node.tracked else None}')
        check('Test 1b: Distance Fusion', node.enriched is not None, f'dist={node.enriched.objects[0].estimated_distance if node.enriched else None}m')
        check('Test 1c: World Model', node.world is not None, f'count={len(node.world.objects) if node.world else 0}')
        check(
            'Test 1d: Inflated Occupancy Grid',
            node.occ is not None and node.occ.info.width == 120,
            f'{node.occ.info.width}x{node.occ.info.height}' if node.occ else 'none',
        )
        check('Test 1e: Local Map (40x40)', node.local_map is not None)

        if node.occ:
            print('\n=== OCCUPANCY GRID SNAPSHOT (20x20 view: D=Drone, !=Lethal, X=Inflated, .=Free) ===')
            print(render_downsampled_grid(node.occ))
            print()

        # Test 1f: Front Optical Flow looming response
        textured = np.zeros((240, 320, 3), dtype=np.uint8)
        rng = np.random.default_rng(42)
        for _ in range(120):
            px, py = int(rng.integers(30, 290)), int(rng.integers(30, 210))
            cv2.rectangle(textured, (px - 5, py - 5), (px + 5, py + 5), (220, 220, 220), -1)
        for scale in [1.0, 1.15, 1.32]:
            M = cv2.getRotationMatrix2D((160, 120), 0.0, scale)
            zoomed = cv2.warpAffine(textured, M, (320, 240))
            node.front_img_pub.publish(make_bgr_image_msg(node, zoomed, 'front_camera_optical'))
            spin_for(node, 0.06)
        check('Test 1f: Front Optical Flow TTC', node.flow_status is not None and node.flow_status.center_ttc < 10.0,
              f'center_ttc={node.flow_status.center_ttc:.2f}s' if node.flow_status else 'none')

        # Test 1g: Downward ArUco Pad Precision Landing target detection
        down_img = np.full((240, 320, 3), 240, dtype=np.uint8)
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(aruco_dict, 0, 80)
        down_img[80:160, 130:210] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        for _ in range(3):
            node.down_img_pub.publish(make_bgr_image_msg(node, down_img, 'downward_camera_link'))
            spin_for(node, 0.08)
        check('Test 1g: Downward ArUco /landing_target', node.landing_target is not None,
              f'offset=({node.landing_target.point.x:.2f},{node.landing_target.point.y:.2f})m' if node.landing_target else 'none')

        # Test 1h: A* Smooth Path Reroute around obstacle
        check('Test 1h: A* Planned Path', node.planned_path is not None and len(node.planned_path.poses) >= 2,
              f'waypoints={len(node.planned_path.poses) if node.planned_path else 0}')

        # Test 2: BehaviorManager Obstacle Response (benign far object[0] + close threat object[1])
        node.warn_pub.publish(Bool(data=True))
        spin_for(node, 0.4)
        check('Test 2: Obstacle Response', node.behavior in ('AVOID_LEFT', 'AVOID_RIGHT', 'CLIMB'), f'behavior={node.behavior}')

        # Test 3: Resume Mission
        node.warn_pub.publish(Bool(data=False))
        node.det_pub.publish(Detections())
        spin_for(node, 2.2)
        check('Test 3: Resume Mission', node.behavior == 'FOLLOW_MISSION', f'behavior={node.behavior}')

        # Test 5: Complete Mission (diagonal corners across 25x25m arena with A* rerouting)
        for _ in range(260):
            node.bat_pub.publish(bat)
            spin_for(node, 0.2)
            if node.last_cmd and abs(node.last_cmd.twist.linear.x) < 1e-4 and abs(node.last_cmd.twist.linear.z) < 1e-4:
                pass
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
        spin_for(node, 0.3)
        wait_for_subs(node, [node.odom_pub])
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.pose.pose.position.z = 2.0
        odom.pose.pose.orientation.w = 1.0
        node.last_cmd = None
        for _ in range(60):
            odom.header.stamp = node.get_clock().now().to_msg()
            node.odom_pub.publish(odom)
            spin_for(node, 0.05)
            if node.last_cmd is not None:
                break

        spin_for(node, 3.8)
        check('Test 6: Odometry Watchdog (FREEZE -> HOVER -> EMERGENCY_LAND)', node.last_cmd is not None and node.last_cmd.twist.linear.z < -0.1)
    finally:
        mc_wd = wd_procs[0]
        stop_procs(wd_procs)
        _, wd_err = mc_wd.communicate(timeout=2)
        check('Test 6b: Watchdog Hover Log', 'Odometry stale. Hovering...' in wd_err)

    # Phase D: Gazebo Sim Dual-Monocular + IMU + /clock Bridges (Test 7)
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
                '/world/mars_arena/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
                '/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/camera/front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/downward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '--ros-args', '-r', '/world/mars_arena/clock:=/clock',
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ),
    ]
    try:
        for _ in range(40):
            if (node.last_clock is not None and node.last_odom is not None and
                node.last_imu is not None and node.last_front_img is not None and
                node.last_down_img is not None):
                break
            spin_for(node, 0.2)
        check('Test 7a: Gazebo Sim /clock & /odom bridged', node.last_clock is not None and node.last_odom is not None)
        check('Test 7b: Gazebo Sim /imu/data bridged', node.last_imu is not None)
        check(
            'Test 7c: Gazebo Front Mono RGB bridged',
            node.last_front_img is not None,
            f'{node.last_front_img.width}x{node.last_front_img.height}' if node.last_front_img else 'no image',
        )
        check(
            'Test 7d: Gazebo Downward Mono RGB bridged',
            node.last_down_img is not None,
            f'{node.last_down_img.width}x{node.last_down_img.height}' if node.last_down_img else 'no image',
        )
    finally:
        stop_procs(gz_procs)

    # Phase E: ArduPilot MAVROS HAL Adapter Verification (Test 8)
    node.reset_observations()
    hal_proc = subprocess.Popen(
        ['ros2', 'run', 'autopilot_bridge_pkg', 'ardupilot_mavros_bridge'],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        mav_odom = Odometry()
        mav_odom.header.frame_id = 'odom'
        mav_odom.pose.pose.orientation.z = math.sin(math.pi / 4.0)  # +90 deg yaw
        mav_odom.pose.pose.orientation.w = math.cos(math.pi / 4.0)
        body_cmd = TwistStamped()
        body_cmd.twist.linear.x = 1.0  # Forward along drone nose (+90 deg yaw -> world +Y)
        ext = ExtendedState()
        ext.landed_state = ExtendedState.LANDED_STATE_ON_GROUND

        hal_ok = False
        for _ in range(50):
            node.mav_odom_pub.publish(mav_odom)
            node.cmd_pub.publish(body_cmd)
            node.mav_ext_pub.publish(ext)
            spin_for(node, 0.1)
            hal_ok = (
                node.mav_vel is not None and
                abs(node.mav_vel.twist.linear.x) < 0.15 and
                node.mav_vel.twist.linear.y > 0.85 and
                node.land_detected is True
            )
            if hal_ok:
                break

        check(
            'Test 8: ArduPilot MAVROS HAL (FLU->ENU & landed_state)',
            hal_ok,
            f'enu=({node.mav_vel.twist.linear.x:.2f},{node.mav_vel.twist.linear.y:.2f}) landed={node.land_detected}' if node.mav_vel else 'no mav_vel',
        )
    finally:
        stop_procs([hal_proc])
        _, hal_err = hal_proc.communicate(timeout=2)
        if not all_passed and hal_err:
            print(hal_err)

    # Phase F: Log-Odds Raycast Free-Space Clearing + ESDF Inflated-Start Escape (Test 9)
    node.reset_observations()
    map_procs = [
        subprocess.Popen(['ros2', 'run', 'world_model_pkg', 'occupancy_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'path_planner'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
    ]
    try:
        wait_for_subs(node, [node.odom_pub, node.mono_scan_pub, node.wp_pub])
        odom0 = Odometry()
        odom0.header.frame_id = 'odom'
        odom0.pose.pose.position.x = 0.0
        odom0.pose.pose.position.y = 0.0
        odom0.pose.pose.position.z = 2.0
        odom0.pose.pose.orientation.w = 1.0

        wp = Point(x=5.0, y=0.0, z=2.0)

        hit_scan = MonoScan()
        hit_scan.header.frame_id = 'base_link'
        hit_scan.angle_min = -0.5235
        hit_scan.angle_increment = 1.047 / 24.0
        hit_scan.range_max = 8.0
        hit_scan.ranges = [8.0] * 24
        hit_scan.ranges[12] = 0.50  # Obstacle close in front (inside inflation ring)
        hit_scan.valid = [True] * 24

        for _ in range(10):
            odom0.header.stamp = node.get_clock().now().to_msg()
            hit_scan.header.stamp = odom0.header.stamp
            node.odom_pub.publish(odom0)
            node.wp_pub.publish(wp)
            node.mono_scan_pub.publish(hit_scan)
            spin_for(node, 0.08)

        spin_for(node, 0.3)
        marked = node.occ_raw is not None and any(v >= 95 for v in node.occ_raw.data)
        escaped = node.planned_path is not None and len(node.planned_path.poses) >= 2

        clear_scan = MonoScan()
        clear_scan.header.frame_id = 'base_link'
        clear_scan.angle_min = -0.5235
        clear_scan.angle_increment = 1.047 / 24.0
        clear_scan.range_max = 8.0
        clear_scan.ranges = [8.0] * 24
        clear_scan.valid = [True] * 24
        for _ in range(14):
            odom0.header.stamp = node.get_clock().now().to_msg()
            clear_scan.header.stamp = odom0.header.stamp
            node.odom_pub.publish(odom0)
            node.mono_scan_pub.publish(clear_scan)
            spin_for(node, 0.08)

        spin_for(node, 0.3)
        cleared = node.occ_raw is not None and max(node.occ_raw.data) == 0
        check('Test 9a: Log-Odds Raycast Marks & Clears Free Space', marked and cleared, f'marked={marked} cleared={cleared}')
        check('Test 9b: ESDF A* B-Spline Escape from Inflated Start', escaped, f'poses={len(node.planned_path.poses) if node.planned_path else 0}')
    finally:
        stop_procs(map_procs)

    # Phase G: False-Marking Prevention & Hardware VIO / Obstacle Relay (Test 10)
    node.reset_observations()
    fp_procs = [
        subprocess.Popen(['ros2', 'run', 'tracking_pkg', 'tracker_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'distance_fusion_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'world_model_pkg', 'occupancy_manager'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen([
            'ros2', 'run', 'autopilot_bridge_pkg', 'ardupilot_mavros_bridge',
            '--ros-args', '-p', 'gps_denied:=true', '-p', 'relay_obstacle_scan:=true',
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
    ]
    try:
        wait_for_subs(node, [node.odom_pub, node.det_pub, node.mono_scan_pub, node.vis_odom_pub])
        odom_fp = Odometry()
        odom_fp.header.frame_id = 'odom'
        odom_fp.pose.pose.position.z = 2.0
        odom_fp.pose.pose.orientation.w = 1.0

        # 10a: Distant horizon-grazing wall (h=252, y_bot=252) must resolve >= 12m instead of fake 2.78m
        det_far = Detections()
        w_far = Detection()
        w_far.label = 'wall'
        w_far.confidence = 0.85
        w_far.x, w_far.y, w_far.width, w_far.height = 576, 0, 64, 252
        w_far.center_x, w_far.center_y = 608.0, 126.0
        for _ in range(5):
            odom_fp.header.stamp = node.get_clock().now().to_msg()
            w_far.stamp = odom_fp.header.stamp
            det_far.detections = [w_far]
            node.odom_pub.publish(odom_fp)
            node.det_pub.publish(det_far)
            spin_for(node, 0.1)

        far_rejected = (node.enriched is not None and
                        any(o.label == 'wall' and o.estimated_distance >= 12.0 and o.threat_score == 0.0
                            for o in node.enriched.objects))
        check('Test 10a: Distant Wall IPM Rejects Hallucination', far_rejected,
              f'dist={node.enriched.objects[0].estimated_distance:.1f}m' if node.enriched else 'none')

        # 10b: Single-frame scan noise must NOT mark occupancy_grid >= 95
        node.occ_raw = None
        odom_fp.header.stamp = node.get_clock().now().to_msg()
        node.odom_pub.publish(odom_fp)
        spin_for(node, 0.1)
        one_shot = MonoScan()
        one_shot.header.stamp = node.get_clock().now().to_msg()
        one_shot.header.frame_id = 'base_link'
        one_shot.angle_min = -0.5235
        one_shot.angle_increment = 1.047 / 24.0
        one_shot.range_max = 8.0
        one_shot.ranges = [8.0] * 24
        one_shot.ranges[12] = 1.5
        one_shot.valid = [True] * 24
        node.mono_scan_pub.publish(one_shot)
        for _ in range(10):
            spin_for(node, 0.05)
            if node.occ_raw is not None:
                break
        single_shot_ignored = (node.occ_raw is not None and max(node.occ_raw.data) < 95)
        check('Test 10b: Single-Frame Glitch Rejected by Log-Odds Threshold', single_shot_ignored,
              f'max_cost={max(node.occ_raw.data) if node.occ_raw else None}')

        # 10c: ArduPilot Hardware VIO + ObstacleDistance relay
        vo = Odometry()
        vo.header.frame_id = 'odom'
        vo.pose.pose.position.x = 1.25
        for _ in range(5):
            vo.header.stamp = node.get_clock().now().to_msg()
            one_shot.header.stamp = vo.header.stamp
            node.vis_odom_pub.publish(vo)
            node.mono_scan_pub.publish(one_shot)
            spin_for(node, 0.08)
        relay_ok = (node.mav_vp is not None and abs(node.mav_vp.pose.position.x - 1.25) < 0.05 and
                    node.mav_obs is not None and len(node.mav_obs.ranges) == 24)
        check('Test 10c: Hardware VIO & OBSTACLE_DISTANCE Relay', relay_ok)
    finally:
        stop_procs(fp_procs)

    # Phase H: V8 Close-Wall Clipping, Anti-Tunneling, 20Hz Safety Bubble & ArduPilot NaN Rays (Test 11)
    node.reset_observations()
    v8_procs = [
        subprocess.Popen(['ros2', 'run', 'tracking_pkg', 'tracker_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'navigation_pkg', 'distance_fusion_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'planning_pkg', 'path_planner'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen([
            'ros2', 'run', 'autopilot_bridge_pkg', 'ardupilot_mavros_bridge',
            '--ros-args', '-p', 'gps_denied:=true', '-p', 'relay_obstacle_scan:=true',
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
    ]
    try:
        spin_for(node, 1.0)
        # 11a: Lower-FOV-clipped close wall (y=60..476, height=416) must NOT report ~5.8m FOV bound
        odom_v8 = Odometry()
        odom_v8.header.frame_id = 'odom'
        odom_v8.pose.pose.position.z = 2.5
        odom_v8.pose.pose.orientation.w = 1.0
        det_close = Detections()
        w_close = Detection()
        w_close.label = 'wall'
        w_close.confidence = 0.90
        w_close.x, w_close.y, w_close.width, w_close.height = 220, 60, 120, 416
        w_close.center_x, w_close.center_y = 280.0, 268.0
        for _ in range(5):
            odom_v8.header.stamp = node.get_clock().now().to_msg()
            w_close.stamp = odom_v8.header.stamp
            det_close.detections = [w_close]
            node.odom_pub.publish(odom_v8)
            node.det_pub.publish(det_close)
            spin_for(node, 0.1)
        close_wall_ok = (node.enriched is not None and
                         any(o.label == 'wall' and 0.35 <= o.estimated_distance <= 2.5
                             for o in node.enriched.objects))
        check('Test 11a: Lower-FOV Clipped Wall Reports <= 2.5m', close_wall_ok,
              f'dist={node.enriched.objects[0].estimated_distance:.2f}m' if node.enriched else 'none')

        # 11b: Inflated start next to raw cost=100 wall core must NEVER tunnel across wall
        grid = OccupancyGrid()
        grid.header.frame_id = 'odom'
        grid.info.resolution = 0.25
        grid.info.width = 60
        grid.info.height = 60
        grid.info.origin.position.x = -7.5
        grid.info.origin.position.y = -7.5
        grid.info.origin.orientation.w = 1.0
        data = [0] * (60 * 60)
        # Short wall segment x=[1.25..1.50] (gx=35), y=[-0.75..0.75] (gy=27..32) + soft inflation (97) around it
        for gy in range(25, 35):
            for gx in range(33, 38):
                if 27 <= gy <= 32 and gx == 35:
                    data[gy * 60 + gx] = 100
                elif 26 <= gy <= 33 and 34 <= gx <= 36:
                    data[gy * 60 + gx] = 97
        grid.data = data

        odom_buf = Odometry()
        odom_buf.header.frame_id = 'odom'
        odom_buf.pose.pose.position.x = 1.10  # inside gx=34 soft lethal buffer (cost=97) next to core wall (gx=35)
        odom_buf.pose.pose.position.y = 0.0
        odom_buf.pose.pose.position.z = 2.0
        odom_buf.pose.pose.orientation.w = 1.0
        goal_w = Point(x=4.5, y=0.0, z=2.0)
        node.planned_path = None
        for _ in range(8):
            now_msg = node.get_clock().now().to_msg()
            odom_buf.header.stamp = now_msg
            grid.header.stamp = now_msg
            node.odom_pub.publish(odom_buf)
            node.occ_pub.publish(grid)
            node.wp_pub.publish(goal_w)
            spin_for(node, 0.1)

        tunnel_free = False
        if node.planned_path is not None and len(node.planned_path.poses) >= 2:
            tunnel_free = True
            for ps in node.planned_path.poses:
                gx = int(math.floor((ps.pose.position.x + 7.5) / 0.25))
                gy = int(math.floor((ps.pose.position.y + 7.5) / 0.25))
                if 0 <= gx < 60 and 0 <= gy < 60 and data[gy * 60 + gx] >= 100:
                    tunnel_free = False
                    break
        check('Test 11b: PathPlanner Never Tunnels Through Raw Wall Core (cost=100)', tunnel_free,
              f'poses={len(node.planned_path.poses) if node.planned_path else 0}')

        # 11d: ArduPilot invalid-ray NaN emission on /mavros/obstacle/send
        nan_scan = MonoScan()
        nan_scan.header.frame_id = 'base_link'
        nan_scan.angle_min = -0.5235
        nan_scan.angle_increment = 1.047 / 24.0
        nan_scan.range_max = 8.0
        nan_scan.ranges = [8.0] * 24
        nan_scan.ranges[12] = 1.5
        nan_scan.valid = [False] * 24
        nan_scan.valid[12] = True
        node.mav_obs = None
        for _ in range(5):
            nan_scan.header.stamp = node.get_clock().now().to_msg()
            node.mono_scan_pub.publish(nan_scan)
            spin_for(node, 0.08)
        nan_ok = (node.mav_obs is not None and len(node.mav_obs.ranges) == 24 and
                  math.isnan(node.mav_obs.ranges[0]) and abs(node.mav_obs.ranges[12] - 1.5) < 0.05)
        check('Test 11d: ArduPilot Invalid Rays Emit NaN Instead of Fake 8m Clear', nan_ok)
    finally:
        stop_procs(v8_procs)

    # 11c: MissionController 20 Hz Safety Bubble halts/repels inward velocity before wall impact
    node.reset_observations()
    mc_proc = [subprocess.Popen(['ros2', 'run', 'isdc_autonomy', 'mission_controller'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)]
    try:
        spin_for(node, 0.8)
        grid_sb = OccupancyGrid()
        grid_sb.header.frame_id = 'odom'
        grid_sb.info.resolution = 0.25
        grid_sb.info.width = 40
        grid_sb.info.height = 40
        grid_sb.info.origin.position.x = -5.0
        grid_sb.info.origin.position.y = -5.0
        grid_sb.info.origin.orientation.w = 1.0
        sb_data = [0] * (40 * 40)
        for gy in range(16, 25):
            for gx in range(23, 27):  # x=[0.75..1.50] right ahead of drone at (0.35, 0.0)
                sb_data[gy * 40 + gx] = 100
        grid_sb.data = sb_data

        # First reach takeoff z=2.0m at x=0.0, then step to x=0.35m directly facing wall/scan
        odom_sb = Odometry()
        odom_sb.header.frame_id = 'odom'
        odom_sb.pose.pose.position.z = 2.0
        odom_sb.pose.pose.orientation.w = 1.0
        for _ in range(6):
            odom_sb.header.stamp = node.get_clock().now().to_msg()
            node.odom_pub.publish(odom_sb)
            spin_for(node, 0.08)

        close_scan = MonoScan()
        close_scan.header.frame_id = 'base_link'
        close_scan.angle_min = -0.5235
        close_scan.angle_increment = 1.047 / 24.0
        close_scan.range_max = 8.0
        close_scan.ranges = [8.0] * 24
        close_scan.ranges[11] = 0.62
        close_scan.ranges[12] = 0.60
        close_scan.valid = [True] * 24
        odom_sb.pose.pose.position.x = 0.35
        node.last_cmd = None
        for _ in range(8):
            now_msg = node.get_clock().now().to_msg()
            odom_sb.header.stamp = now_msg
            grid_sb.header.stamp = now_msg
            close_scan.header.stamp = now_msg
            node.odom_pub.publish(odom_sb)
            node.occ_pub.publish(grid_sb)
            node.mono_scan_pub.publish(close_scan)
            spin_for(node, 0.08)
        bubble_ok = (node.last_cmd is not None and node.last_cmd.twist.linear.x <= 0.05)
        check('Test 11c: 20 Hz Safety Bubble Brakes/Repels Before Wall Impact', bubble_ok,
              f'cmd_vx={node.last_cmd.twist.linear.x:.2f}' if node.last_cmd else 'none')
    finally:
        stop_procs(mc_proc)

    node.destroy_node()
    rclpy.shutdown()
    print('\nALL TESTS PASSED' if all_passed else '\nSOME TESTS FAILED')
    return 0 if all_passed else 1


if __name__ == '__main__':
    sys.exit(run_suite())
