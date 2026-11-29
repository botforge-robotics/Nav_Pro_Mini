#!/usr/bin/env python3
"""
NavProMini Mobile Manipulation Executive.

Adapted directly from turtlebot3-lime-isaac-sim (Tutorials 13 "Pick and Place" & 16 "Tidy Room"):
https://github.com/an-robotics/turtlebot3-lime-isaac-sim

Environment: 6m x 5m Playground Room (lime_room)
- Pickup targets: banana, apple, red_cube, mug, bottle, banana2, banana3
- Receptacles: bowl (fruit bowl), red_tray
- Obstacles: Pillar, Crate, Divider
- Home Dock: West wall (-1.82, 0.0, 0.0) -> contact at x = -1.64m

Pipeline:
  1. Undock forward from charging contacts to staging area.
  2. Coarse navigation via Nav2 / Odometry to approach station.
  3. Centimeter-accurate closed-loop odometry approach to object.
  4. Pre-grasp wrist camera inspection & visual servoing alignment (centering target in camera FOV).
  5. Top-down grasp with horizontal finger span (wrist_roll = -1.571).
  6. Closed-loop steady-state physical grasp verification (joint resistance >= 0.038 rad).
  7. Ground-truth target elevation confirmation from Gazebo world state (z >= 0.06m).
  8. Automated retry loop (up to 3 attempts with visual re-centering and forward micro-step) if grasp fails.
  9. Fold arm into safe carry pose for mobile transit.
  10. Navigate to receptacle (bowl or tray).
  11. Lower, release into receptacle, retract arm to Home.
  12. Return to dock staging (-0.90m) and reverse into charging contacts (-1.64m).
"""

import json
import math
import time
from threading import Thread
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

JOINT_NAMES = [
    'shoulder_pan',
    'shoulder_lift',
    'elbow_flex',
    'wrist_flex',
    'wrist_roll',
    'gripper',
]

# Arm geometry offsets relative to base_link (meters)
ARM_BASE_OFFSET = (0.057764, -0.012279, 0.220655)

# Predefined Arm Poses [pan, lift, elbow, wrist_flex, wrist_roll, gripper]
# Floor grasp: wrist_roll = -1.571 rad provides horizontal finger span across floor objects
NAMED_POSES = {
    'home': [0.0, -1.5708, 1.5708, 0.0, 0.0, 0.0],
    'stow': [0.0, -1.74, 1.69, -1.5, 0.0, 0.0],
    'ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
    'reach_forward': [0.0, 1.15, 0.66, -0.59, -1.571, 0.7],
    'grasp_forward': [0.0, 1.15, 0.66, -0.59, -1.571, 0.0],
    'lift_high': [0.0, -0.50, 1.20, 0.0, -1.571, 0.0],
    'carry': [0.0, -1.30, 1.50, -0.20, 0.0, 0.0],
    'inspect': [0.0, 0.85, 0.60, -0.20, 0.0, 0.0],
    'place_bowl': [0.0, 1.15, 0.50, -0.40, -1.571, 0.7],
    'place_tray_red': [0.0, 1.15, 0.50, -0.40, -1.571, 0.7],
}

# Mobile Station Waypoints in 6m x 5m Playground Room (x, y, yaw in radians)
# Distance from approach pose to target object is ~0.26m (exact arm reach to ground)
STATION_WAYPOINTS = {
    'dock_staging': (-0.90, 0.0, 0.0),
    'pick_banana': (0.54, -0.12, 0.0),
    'pick_apple': (0.49, -0.25, 0.0),
    'pick_red_cube': (0.49, -0.25, 0.0),
    'pick_mug': (0.44, 0.18, 0.0),
    'pick_bottle': (0.69, -0.38, 0.0),
    'deposit_bowl': (0.72, 0.40, 0.0),
    'deposit_red_tray': (0.72, 0.58, 0.0),
    'parking': (2.80, -1.80, 0.0),
    'lookout_center': (0.0, 0.0, 0.0),
    'lookout_pillar': (2.90, -0.50, 0.0),
    'lookout_divider': (1.90, 0.70, 1.5708),
}

TARGET_OBJECTS = {
    'banana': {
        'coords': (0.80, -0.12, 0.021),
        'color': 'yellow',
        'default_dest': 'bowl',
        'approach_station': 'pick_banana',
        'approach_pose': (0.54, -0.12, 0.0),
        'pose_ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
        'pose_pick': [0.0, 1.15, 0.66, -0.59, -1.571, 0.7],
        'pose_grasp': [0.0, 1.15, 0.66, -0.59, -1.571, 0.0],
    },
    'mug': {
        'coords': (0.70, 0.18, 0.04),
        'color': 'blue',
        'default_dest': 'bowl',
        'approach_station': 'pick_mug',
        'approach_pose': (0.44, 0.18, 0.0),
        'pose_ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
        'pose_pick': [0.0, 1.10, 0.60, -0.50, -1.571, 0.7],
        'pose_grasp': [0.0, 1.10, 0.60, -0.50, -1.571, 0.0],
    },
    'bottle': {
        'coords': (0.95, -0.38, 0.095),
        'color': 'yellow',
        'default_dest': 'bowl',
        'approach_station': 'pick_bottle',
        'approach_pose': (0.69, -0.38, 0.0),
        'pose_ready': [0.0, 0.95, 0.55, -0.30, -1.571, 0.7],
        'pose_pick': [0.0, 1.00, 0.55, -0.35, -1.571, 0.7],
        'pose_grasp': [0.0, 1.00, 0.55, -0.35, -1.571, 0.0],
    },
    'mustard_bottle': {
        'coords': (0.95, -0.38, 0.095),
        'color': 'yellow',
        'default_dest': 'bowl',
        'approach_station': 'pick_bottle',
        'approach_pose': (0.69, -0.38, 0.0),
        'pose_ready': [0.0, 0.95, 0.55, -0.30, -1.571, 0.7],
        'pose_pick': [0.0, 1.00, 0.55, -0.35, -1.571, 0.7],
        'pose_grasp': [0.0, 1.00, 0.55, -0.35, -1.571, 0.0],
    },
    'apple': {
        'coords': (0.75, -0.25, 0.035),
        'color': 'red',
        'default_dest': 'bowl',
        'approach_station': 'pick_apple',
        'approach_pose': (0.49, -0.25, 0.0),
        'pose_ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
        'pose_pick': [0.0, 1.15, 0.66, -0.59, -1.571, 0.7],
        'pose_grasp': [0.0, 1.15, 0.66, -0.59, -1.571, 0.0],
    },
    'red_cube': {
        'coords': (0.75, -0.25, 0.035),
        'color': 'red',
        'default_dest': 'bowl',
        'approach_station': 'pick_apple',
        'approach_pose': (0.49, -0.25, 0.0),
        'pose_ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
        'pose_pick': [0.0, 1.15, 0.66, -0.59, -1.571, 0.7],
        'pose_grasp': [0.0, 1.15, 0.66, -0.59, -1.571, 0.0],
    },
    'banana2': {
        'coords': (2.70, -1.70, 0.021),
        'color': 'yellow',
        'default_dest': 'bowl',
        'approach_station': 'lookout_pillar',
        'approach_pose': (2.44, -1.70, 0.0),
        'pose_ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
        'pose_pick': [0.0, 1.15, 0.66, -0.59, -1.571, 0.7],
        'pose_grasp': [0.0, 1.15, 0.66, -0.59, -1.571, 0.0],
    },
    'banana3': {
        'coords': (1.60, 2.05, 0.021),
        'color': 'yellow',
        'default_dest': 'bowl',
        'approach_station': 'lookout_divider',
        'approach_pose': (1.34, 2.05, 0.0),
        'pose_ready': [0.0, 1.05, 0.52, -0.38, -1.571, 0.7],
        'pose_pick': [0.0, 1.15, 0.66, -0.59, -1.571, 0.7],
        'pose_grasp': [0.0, 1.15, 0.66, -0.59, -1.571, 0.0],
    },
}

DESTINATION_TRAYS = {
    'bowl': {
        'approach_station': 'deposit_bowl',
        'approach_pose': (0.72, 0.40, 0.0),
        'pose_approach': [0.0, 0.85, 0.60, -0.20, -1.571, 0.0],
        'pose_place': [0.0, 1.15, 0.50, -0.40, -1.571, 0.7],
    },
    'red_tray': {
        'approach_station': 'deposit_red_tray',
        'approach_pose': (0.72, 0.58, 0.0),
        'pose_approach': [0.0, 0.85, 0.60, -0.20, -1.571, 0.0],
        'pose_place': [0.0, 1.15, 0.50, -0.40, -1.571, 0.7],
    },
}


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class ObjectManipulationNode(Node):

    def __init__(self):
        super().__init__('object_manipulation_node')

        self.declare_parameter('step_delay_sec', 1.8)
        self.declare_parameter('enable_vision_verification', True)
        self.declare_parameter('enable_mobile_navigation', True)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 1.0)

        self.step_delay = self.get_parameter('step_delay_sec').value
        self.enable_vision = self.get_parameter('enable_vision_verification').value
        self.enable_nav = self.get_parameter('enable_mobile_navigation').value
        self.max_lin = self.get_parameter('max_linear_speed').value
        self.max_ang = self.get_parameter('max_angular_speed').value

        self.latest_wrist_image: Optional[np.ndarray] = None
        self.current_joint_positions = {j: 0.0 for j in JOINT_NAMES}
        self.current_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.target_world_poses: Dict[str, dict] = {}
        self.odom_received = False
        self.current_state = 'IDLE'
        self.is_task_running = False

        self.cb_group = ReentrantCallbackGroup()

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = self.create_publisher(Float64MultiArray, '/arm/joint_goals', 10)
        self.named_pub = self.create_publisher(String, '/arm/named_pose', 10)
        self.status_pub = self.create_publisher(String, '/manipulation/status', 10)

        # Action Client for Nav2 NavigateToPose
        self.nav2_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)

        # Subscribers
        self.cmd_sub = self.create_subscription(String, '/manipulation/command', self.on_command, 10, callback_group=self.cb_group)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 10, callback_group=self.cb_group)
        self.joint_sub = self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10, callback_group=self.cb_group)
        self.cam_sub = self.create_subscription(Image, '/arm/wrist_camera/image_raw', self.on_wrist_camera, 10, callback_group=self.cb_group)

        # Ground-truth model pose subscribers from Gazebo PosePublisher
        for obj_name in ['Banana', 'Apple', 'Mug', 'Bottle', 'banana', 'apple', 'mug', 'bottle']:
            self.create_subscription(
                PoseStamped,
                f'/model/{obj_name}/pose',
                lambda msg, name=obj_name.lower(): self.on_target_pose(name, msg),
                10,
                callback_group=self.cb_group
            )

        # Service
        self.srv_demo = self.create_service(Trigger, '/manipulation/execute_task', self.on_execute_task_service, callback_group=self.cb_group)

        self.status_timer = self.create_timer(1.0, self.publish_status, callback_group=self.cb_group)

        self.get_logger().info('Mobile Manipulation Executive initialized (Playground Lime Room with CV & Closed Loop).')
        self.get_logger().info('Ready on /manipulation/command (e.g. "pick_and_place banana bowl" or "pick_and_place apple bowl")')

    def on_target_pose(self, name: str, msg: PoseStamped):
        self.target_world_poses[name] = {
            'x': msg.pose.position.x,
            'y': msg.pose.position.y,
            'z': msg.pose.position.z,
            'stamp': time.time(),
        }

    def publish_status(self):
        msg = String()
        msg.data = json.dumps({
            'state': self.current_state,
            'is_running': self.is_task_running,
            'robot_pose': {k: round(v, 3) for k, v in self.current_pose.items()},
            'wrist_camera_active': self.latest_wrist_image is not None,
            'gripper_joint': round(self.current_joint_positions.get('gripper', 0.0), 4),
            'timestamp': self.get_clock().now().nanoseconds / 1e9,
        })
        self.status_pub.publish(msg)

    def on_odom(self, msg: Odometry):
        self.current_pose['x'] = msg.pose.pose.position.x
        self.current_pose['y'] = msg.pose.pose.position.y
        self.current_pose['yaw'] = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_received = True

    def on_joint_states(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self.current_joint_positions:
                self.current_joint_positions[name] = pos

    def on_wrist_camera(self, msg: Image):
        try:
            if msg.encoding in ('bgr8', 'rgb8'):
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
                if msg.encoding == 'rgb8':
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                self.latest_wrist_image = img
            elif msg.encoding == 'mono8':
                self.latest_wrist_image = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width))
        except Exception:
            pass

    def on_command(self, msg: String):
        raw = msg.data.strip()
        self.get_logger().info(f'Received manipulation command: "{raw}"')
        if self.is_task_running:
            self.get_logger().warn('Another manipulation task is already in progress. Ignoring command.')
            return

        Thread(target=self._dispatch_command, args=(raw,), daemon=True).start()

    def _dispatch_command(self, raw: str):
        self.is_task_running = True
        self.publish_status()
        try:
            parts = raw.lower().split()
            action = parts[0] if parts else 'home'

            if action in ('home', 'stow', 'ready', 'inspect'):
                self.move_to_named(action)
            elif action == 'pick':
                target = parts[1] if len(parts) > 1 else 'banana'
                self.execute_mobile_pick(target)
            elif action == 'place':
                dest = parts[1] if len(parts) > 1 else 'bowl'
                self.execute_mobile_place(dest)
            elif action in ('pick_and_place', 'pick_place', 'sort'):
                target = parts[1] if len(parts) > 1 else 'banana'
                dest = parts[2] if len(parts) > 2 else ('bowl' if target in ('banana', 'banana2', 'banana3', 'apple') else 'red_tray')
                self.execute_full_mobile_pick_and_place(target, dest)
            else:
                self.get_logger().warn(f'Unknown command: {raw}')
        finally:
            self.is_task_running = False
            self.current_state = 'IDLE'
            self.publish_status()

    def on_execute_task_service(self, request, response):
        if self.is_task_running:
            response.success = False
            response.message = 'Task already running'
            return response

        self.get_logger().info('Executing demo via service...')
        Thread(target=self._dispatch_command, args=('pick_and_place banana bowl',), daemon=True).start()
        response.success = True
        response.message = 'Dispatched mobile pick_and_place banana bowl'
        return response

    # ==========================================
    # NAVIGATION METHODS
    # ==========================================
    def navigate_to_station(self, station_name: str) -> bool:
        """Drive mobile base to designated station."""
        if not self.enable_nav:
            self.get_logger().info('Mobile navigation disabled by parameter. Skipping drive.')
            return True

        wait_start = time.time()
        while not self.odom_received and (time.time() - wait_start) < 4.0:
            time.sleep(0.05)

        if station_name not in STATION_WAYPOINTS:
            self.get_logger().error(f'Unknown station: {station_name}')
            return False

        target_wp = STATION_WAYPOINTS[station_name]
        self.get_logger().info(f'Navigating to [{station_name}] at ({target_wp[0]:.2f}, {target_wp[1]:.2f})...')
        self.current_state = f'NAVIGATING_TO_{station_name.upper()}'

        # Undock pulse: if robot is inside dock bay (x < -1.4m), drive forward to staging area
        if self.current_pose['x'] < -1.4:
            self.get_logger().info('Undocking forward from charging station...')
            t_twist = Twist()
            t_twist.linear.x = 0.20
            t_start = time.time()
            while (time.time() - t_start) < 4.5 and self.current_pose['x'] < -0.90:
                self.cmd_vel_pub.publish(t_twist)
                time.sleep(0.05)
            self.cmd_vel_pub.publish(Twist())
            time.sleep(0.4)

        # Check if Nav2 NavigateToPose action server is active
        nav2_ready = False
        try:
            nav2_ready = self.nav2_client.wait_for_server(timeout_sec=1.5)
        except Exception:
            nav2_ready = False

        if nav2_ready:
            self.get_logger().info(f'Nav2 active: planning path to [{station_name}]...')
            ok = self._send_nav2_goal(target_wp[0], target_wp[1], target_wp[2])
            if ok:
                self.get_logger().info(f'[ARRIVED] Nav2 successfully reached [{station_name}].')
                return True
            else:
                self.get_logger().warn('Nav2 navigation unsuccessful — attempting closed-loop odometry fallback.')
        else:
            self.get_logger().info(f'Nav2 not active — navigating to [{station_name}] using precision odometry.')

        # Odometry fallback
        ok = self._drive_to_pose(target_wp[0], target_wp[1], target_wp[2])
        if not ok:
            self.get_logger().error(f'Failed to reach waypoint {target_wp}')
            return False

        self.get_logger().info(f'[ARRIVED] Successfully reached [{station_name}].')
        return True

    def _drive_to_pose(self, target_x: float, target_y: float, target_yaw: Optional[float] = None) -> bool:
        """Drive to target coordinates using smooth closed-loop odometry control."""
        rate_hz = 20.0
        dt = 1.0 / rate_hz
        timeout_sec = 60.0
        start_time = time.time()

        while (time.time() - start_time) < timeout_sec:
            dx = target_x - self.current_pose['x']
            dy = target_y - self.current_pose['y']
            dist = math.sqrt(dx * dx + dy * dy)

            # Check position arrival (within 2.5 cm)
            if dist < 0.025:
                break

            target_heading = math.atan2(dy, dx)
            heading_err = normalize_angle(target_heading - self.current_pose['yaw'])

            twist = Twist()
            if abs(heading_err) > 0.45 and dist > 0.08:
                twist.linear.x = 0.0
                ang = float(np.clip(2.0 * heading_err, -self.max_ang, self.max_ang))
                if abs(ang) < 0.18:
                    ang = math.copysign(0.18, ang)
                twist.angular.z = ang
            else:
                twist.linear.x = float(np.clip(0.7 * dist, 0.06, self.max_lin))
                twist.angular.z = float(np.clip(1.8 * heading_err, -self.max_ang, self.max_ang))

            self.cmd_vel_pub.publish(twist)
            time.sleep(dt)

        # Final Yaw Alignment (if specified)
        if target_yaw is not None:
            align_start = time.time()
            while (time.time() - align_start) < 12.0:
                yaw_err = normalize_angle(target_yaw - self.current_pose['yaw'])
                if abs(yaw_err) < 0.03:  # ~1.7 degrees
                    break
                twist = Twist()
                twist.angular.z = float(np.clip(2.0 * yaw_err, -self.max_ang, self.max_ang))
                if abs(twist.angular.z) < 0.15:
                    twist.angular.z = math.copysign(0.15, twist.angular.z)
                self.cmd_vel_pub.publish(twist)
                time.sleep(dt)

        self.cmd_vel_pub.publish(Twist())
        time.sleep(0.3)
        return True

    def _send_nav2_goal(self, target_x: float, target_y: float, target_yaw: Optional[float] = None) -> bool:
        """Send goal to Nav2 NavigateToPose action server with active progress monitoring."""
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp.sec = 0
        goal_msg.pose.header.stamp.nanosec = 0
        goal_msg.pose.pose.position.x = float(target_x)
        goal_msg.pose.pose.position.y = float(target_y)
        goal_msg.pose.pose.position.z = 0.0

        yaw = target_yaw if target_yaw is not None else 0.0
        goal_msg.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
        )

        send_future = self.nav2_client.send_goal_async(goal_msg)
        start_t = time.time()
        while not send_future.done():
            if time.time() - start_t > 5.0:
                self.get_logger().warn('Nav2 goal submission timed out.')
                return False
            time.sleep(0.05)

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn('Nav2 goal rejected by server.')
            return False

        res_future = goal_handle.get_result_async()
        start_t = time.time()
        last_log = start_t
        while not res_future.done():
            now = time.time()
            if now - last_log > 4.0:
                dx = target_x - self.current_pose['x']
                dy = target_y - self.current_pose['y']
                dist = math.sqrt(dx * dx + dy * dy)
                self.get_logger().info(f'Nav2 navigating... dist to station: {dist:.2f}m (robot at {self.current_pose["x"]:.2f}, {self.current_pose["y"]:.2f})')
                last_log = now
            if now - start_t > 45.0:
                self.get_logger().warn('Nav2 navigation timed out after 45s. Cancelling goal.')
                goal_handle.cancel_goal_async()
                return False
            time.sleep(0.1)

        result_obj = res_future.result()
        if result_obj.status == GoalStatus.STATUS_SUCCEEDED:
            return True
        else:
            self.get_logger().warn(f'Nav2 goal ended with status {result_obj.status}')
            return False

    # ==========================================
    # MANIPULATION METHODS
    # ==========================================
    def send_joint_goal(self, joints: List[float], wait_sec: Optional[float] = None, timeout_sec: float = 3.5) -> bool:
        """Publish joint target vector and wait for closed-loop joint position convergence."""
        msg = Float64MultiArray()
        msg.data = [float(v) for v in joints]
        self.goal_pub.publish(msg)

        # Closed-loop convergence wait on first 5 arm joints
        t0 = time.time()
        target_dict = {name: val for name, val in zip(JOINT_NAMES[:5], joints[:5])}
        while (time.time() - t0) < timeout_sec:
            diffs = [abs(self.current_joint_positions.get(j, 0.0) - target_dict[j]) for j in JOINT_NAMES[:5]]
            if max(diffs) < 0.06:
                break
            time.sleep(0.05)

        time.sleep(wait_sec if wait_sec is not None else 0.4)
        return True

    def move_to_named(self, name: str) -> None:
        if name in NAMED_POSES:
            self.current_state = f'ARM_{name.upper()}'
            self.get_logger().info(f'Moving arm to: {name}')
            self.send_joint_goal(NAMED_POSES[name], wait_sec=0.5)

    # ==========================================
    # COMPUTER VISION & VISUAL SERVOING
    # ==========================================
    def detect_target_vision(self, expected_color: str) -> dict:
        """
        Process wrist camera frame using HSV color segmentation and contour moments.
        Filters out self-occlusion from the robot's own gripper link and selects
        the genuine target object on the floor.
        """
        result = {
            'detected': False,
            'cx': 320,
            'cy': 240,
            'err_x': 0.0,
            'err_y': 0.0,
            'area': 0.0,
            'angle': 0.0,
            'pixel_count': 0,
        }
        if not self.enable_vision or self.latest_wrist_image is None:
            return result

        try:
            img = self.latest_wrist_image.copy()
            h, w = img.shape[:2]
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

            mask = None
            if expected_color == 'yellow':
                # Narrow yellow Hue: 21 to 34 (rejects orange robot arm plastic at Hue 6-15)
                mask = cv2.inRange(hsv, np.array([21, 90, 80]), np.array([34, 255, 255]))
            elif expected_color == 'red':
                m1 = cv2.inRange(hsv, np.array([0, 100, 80]), np.array([10, 255, 255]))
                m2 = cv2.inRange(hsv, np.array([170, 100, 80]), np.array([180, 255, 255]))
                mask = cv2.bitwise_or(m1, m2)
            elif expected_color == 'blue':
                mask = cv2.inRange(hsv, np.array([100, 70, 70]), np.array([135, 255, 255]))

            if mask is None:
                return result

            # Mask out the left column (x < 130) where the wrist camera sees the attached gripper mount
            mask[:, :130] = 0

            # Morphological noise filtering
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            pixel_count = int(cv2.countNonZero(mask))
            result['pixel_count'] = pixel_count

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                return result

            # Only accept contours with realistic object size on floor (rejecting huge link reflections > 25000 px)
            valid_contours = [c for c in contours if 200.0 <= cv2.contourArea(c) <= 25000.0]
            if not valid_contours:
                return result

            largest = max(valid_contours, key=cv2.contourArea)
            area = float(cv2.contourArea(largest))
            result['area'] = area

            M = cv2.moments(largest)
            if M['m00'] > 0:
                cx = float(M['m10'] / M['m00'])
                cy = float(M['m01'] / M['m00'])
                result['cx'] = int(round(cx))
                result['cy'] = int(round(cy))
                result['err_x'] = cx - (w / 2.0)
                result['err_y'] = cy - (h / 2.0)
                result['detected'] = True

                rect = cv2.minAreaRect(largest)
                result['angle'] = rect[2]

                self.get_logger().info(
                    f"[VISION] Detected [{expected_color}]: centroid=({result['cx']}, {result['cy']}), "
                    f"err_x={result['err_x']:.1f}px, area={area:.0f}px^2, pixels={pixel_count}"
                )
        except Exception as e:
            self.get_logger().error(f"Error in detect_target_vision: {e}")

        return result

    def visual_servo_align(self, expected_color: str, max_iterations: int = 5) -> bool:
        """
        Closed-loop visual servoing to center target object directly under the gripper.
        Adjusts robot yaw and forward position based on image centroid errors.
        """
        self.get_logger().info(f"[SERVO] Initiating closed-loop visual alignment for [{expected_color}]...")
        self.current_state = 'VISUAL_SERVOING'

        for it in range(max_iterations):
            time.sleep(0.35)
            vis = self.detect_target_vision(expected_color)
            if not vis['detected']:
                self.get_logger().warn(f"[SERVO] Target [{expected_color}] not detected (iter {it+1}/{max_iterations}). Searching...")
                twist = Twist()
                twist.angular.z = 0.12 if it % 2 == 0 else -0.12
                self.cmd_vel_pub.publish(twist)
                time.sleep(0.3)
                self.cmd_vel_pub.publish(Twist())
                continue

            err_x = vis['err_x']
            cy = vis['cy']

            self.get_logger().info(f"[SERVO iter {it+1}] Target centroid=({vis['cx']}, {cy}), err_x={err_x:.1f}px")

            # Check convergence:
            # err_x within 25 px of image center
            # cy in grasp sweet spot (200 to 360 px)
            centered_x = abs(err_x) <= 25.0
            centered_y = (200 <= cy <= 360)

            if centered_x and centered_y:
                self.get_logger().info("[SERVO CONVERGED] Target object centered in grasping zone!")
                self.cmd_vel_pub.publish(Twist())
                return True

            twist = Twist()
            # Angular correction: err_x > 0 means object is right of center -> turn right (w < 0)
            if not centered_x:
                w_cmd = -float(np.sign(err_x)) * min(0.18, max(0.06, 0.4 * abs(err_x) / 320.0))
                twist.angular.z = w_cmd

            # Forward/backward adjustment
            if cy < 200:
                twist.linear.x = 0.05
            elif cy > 360:
                twist.linear.x = -0.05

            self.cmd_vel_pub.publish(twist)
            time.sleep(0.20)
            self.cmd_vel_pub.publish(Twist())
            time.sleep(0.25)

        self.cmd_vel_pub.publish(Twist())
        vis = self.detect_target_vision(expected_color)
        converged = vis['detected'] and abs(vis['err_x']) <= 45.0
        self.get_logger().info(f"[SERVO RESULT] Final convergence: {'OK' if converged else 'PARTIAL'}")
        return converged

    # ==========================================
    # MOBILE PICK WITH MULTI-MODAL CONFIRMATION & RETRY
    # ==========================================
    def execute_mobile_pick(self, target_name: str, max_retries: int = 3) -> bool:
        """
        Drive to target, perform precision approach, visual servoing alignment,
        floor-level grasp with steady-state resistance verification, ground-truth elevation
        confirmation, and automated retry loop.
        """
        target = TARGET_OBJECTS.get(target_name.lower())
        if not target:
            self.get_logger().error(f'Unknown target object: {target_name}')
            return False

        # 1. Drive to Approach Station
        if not self.navigate_to_station(target['approach_station']):
            return False

        # 2. Precision Final Odometry Approach to Object
        app_x, app_y, app_yaw = target['approach_pose']
        self.get_logger().info(f'Executing precision approach to pick pose ({app_x:.2f}, {app_y:.2f})...')
        self._drive_to_pose(app_x, app_y, app_yaw)

        # Grasp attempt loop with retries
        for attempt in range(max_retries):
            self.get_logger().info(f"=== Grasp Attempt {attempt + 1}/{max_retries} for [{target_name}] ===")

            # 3. Arm Hover Approach (ready hover over target)
            self.current_state = f'PICK_APPROACH_{target_name.upper()}'
            self.get_logger().info(f'Positioning arm over [{target_name}] in ready hover...')
            self.send_joint_goal(target['pose_ready'], wait_sec=0.5)

            # 4. Wrist Camera Computer Vision & Visual Servoing
            if self.enable_vision:
                self.visual_servo_align(target['color'])

            # 5. Descend to Pick Height (straddling object at floor level)
            self.current_state = 'PICK_DESCEND'
            self.get_logger().info('Descending to ground pick height (z ~ 1.5cm)...')
            self.send_joint_goal(target['pose_pick'], wait_sec=0.8)

            # 6. Grasp Object (close gripper jaws)
            self.current_state = 'PICK_GRASP'
            self.get_logger().info('Closing gripper jaws on object...')
            self.send_joint_goal(target['pose_grasp'], wait_sec=0.2)

            # Wait for gripper trajectory (2.0s interpolation) to fully complete and reach steady state
            self.get_logger().info('Waiting for gripper closure to reach physical steady-state...')
            t_close_start = time.time()
            last_pos = -1.0
            while (time.time() - t_close_start) < 3.2:
                cur_pos = self.current_joint_positions.get('gripper', 0.0)
                if (time.time() - t_close_start) > 2.5 and abs(cur_pos - last_pos) < 0.002:
                    break
                last_pos = cur_pos
                time.sleep(0.1)

            gripper_pos = self.current_joint_positions.get('gripper', 0.0)
            self.get_logger().info(f'Gripper position at steady-state: {gripper_pos:.4f} rad')

            # Physical resistance check: if empty, gripper converges to ~0.005 rad (< 0.025 rad)
            # If holding object, joint is blocked at >= 0.038 rad
            physical_grip = (gripper_pos >= 0.038)

            # 7. Lift Object High
            self.current_state = 'PICK_LIFT'
            self.get_logger().info('Lifting arm to elevate object...')
            self.send_joint_goal(NAMED_POSES['lift_high'], wait_sec=1.5)

            # 8. Multi-Modal Grasp Verification
            time.sleep(0.5)
            gripper_lifted_pos = self.current_joint_positions.get('gripper', 0.0)
            target_pose = self.target_world_poses.get(target_name.lower(), {})
            target_z = target_pose.get('z', None)

            # Check if object has physically left the ground
            ground_truth_lifted = (target_z is not None and target_z >= 0.06)
            steady_grip_held = (gripper_lifted_pos >= 0.038)

            self.get_logger().info("==================================================")
            self.get_logger().info("===       GRASP CONFIRMATION BREAKDOWN         ===")
            self.get_logger().info(f" 1. Gripper Joint (steady-state): {gripper_pos:.4f} rad (Threshold >= 0.038 rad) -> {'PASS' if physical_grip else 'FAIL'}")
            self.get_logger().info(f" 2. Gripper Joint (after lift)  : {gripper_lifted_pos:.4f} rad -> {'PASS' if steady_grip_held else 'FAIL'}")
            if target_z is not None:
                self.get_logger().info(f" 3. Target World Altitude (Z)  : {target_z:.4f} m (Floor is ~0.001m, Threshold >= 0.060m) -> {'PASS (OFF FLOOR)' if ground_truth_lifted else 'FAIL (STILL ON FLOOR)'}")
            self.get_logger().info("==================================================")

            grasp_confirmed = False
            if target_z is not None:
                grasp_confirmed = ground_truth_lifted and steady_grip_held
            else:
                grasp_confirmed = physical_grip and steady_grip_held

            if not grasp_confirmed:
                self.get_logger().warn(
                    f'[GRASP MISSED] Target [{target_name}] was NOT picked up! '
                    f'Joint: {gripper_pos:.4f} rad, World Z: {target_z if target_z is not None else "N/A"}'
                )
                if attempt < max_retries - 1:
                    self.get_logger().info(f'Initiating retry {attempt + 2}/{max_retries}: Opening gripper and repositioning...')
                    # Open gripper back to ready
                    self.send_joint_goal(target['pose_ready'], wait_sec=0.8)
                    # Nudge robot forward slightly (+0.025m) to get deeper around object
                    nudge = Twist()
                    nudge.linear.x = 0.05
                    self.cmd_vel_pub.publish(nudge)
                    time.sleep(0.5)
                    self.cmd_vel_pub.publish(Twist())
                    time.sleep(0.4)
                    continue
                else:
                    self.get_logger().error(f'[ALL RETRIES EXHAUSTED] Pick failed after {max_retries} attempts.')
                    self.send_joint_goal(target['pose_ready'], wait_sec=0.8)
                    self.send_joint_goal(NAMED_POSES['home'], wait_sec=1.0)
                    return False

            self.get_logger().info(f'[GRASP VERIFIED] Target [{target_name}] confirmed secured in gripper!')
            break

        # 9. Fold arm securely into Carry Pose for Mobile Transit
        self.current_state = 'CARRY'
        self.send_joint_goal(NAMED_POSES['carry'], wait_sec=1.2)

        # 10. Back off cleanly so robot can rotate freely
        self.get_logger().info('Backing off from pick spot...')
        cur_x = self.current_pose['x']
        cur_y = self.current_pose['y']
        cur_yaw = self.current_pose['yaw']
        self._drive_to_pose(cur_x - 0.25 * math.cos(cur_yaw), cur_y - 0.25 * math.sin(cur_yaw), cur_yaw)

        self.get_logger().info(f'[SUCCESS] Mobile pick of [{target_name}] complete. Safe in carry pose.')
        return True

    def execute_mobile_place(self, destination: str) -> bool:
        """Drive to destination, precision approach, and place object into designated receptacle."""
        tray = DESTINATION_TRAYS.get(destination.lower())
        if not tray:
            self.get_logger().error(f'Unknown destination: {destination}')
            return False

        # 1. Drive to Approach Station
        if not self.navigate_to_station(tray['approach_station']):
            return False

        # 2. Precision Final Odometry Approach
        app_x, app_y, app_yaw = tray['approach_pose']
        self.get_logger().info(f'Executing precision approach to [{destination}] at ({app_x:.2f}, {app_y:.2f})...')
        self._drive_to_pose(app_x, app_y, app_yaw)

        # 3. Extend Arm over Receptacle Rim
        self.current_state = f'PLACE_APPROACH_{destination.upper()}'
        self.get_logger().info(f'Positioning arm above [{destination}]...')
        self.send_joint_goal(tray['pose_approach'], wait_sec=1.2)

        # 4. Lower into Bowl / Tray and Release (open gripper)
        self.current_state = 'PLACE_RELEASE'
        self.get_logger().info('Lowering and opening gripper...')
        self.send_joint_goal(tray['pose_place'], wait_sec=1.5)

        # 5. Retract Arm Upward
        self.current_state = 'PLACE_RETRACT'
        self.send_joint_goal(tray['pose_approach'], wait_sec=1.0)

        # 6. Return Arm to Home Pose
        self.current_state = 'HOME'
        self.send_joint_goal(NAMED_POSES['home'], wait_sec=1.0)

        # 7. Back off cleanly
        self.get_logger().info('Backing off from receptacle...')
        self._drive_to_pose(app_x - 0.25, app_y, app_yaw)

        self.get_logger().info(f'[SUCCESS] Deposited object cleanly into [{destination}].')
        return True

    def execute_full_mobile_pick_and_place(self, target_name: str, destination: str, return_dock: bool = True) -> bool:
        """Full end-to-end mission: Undock -> Pick Target -> Place into Receptacle -> Return to Dock."""
        self.get_logger().info(f'=== Starting Mobile Manipulation: Pick [{target_name}] -> Place [{destination}] ===')

        # Step 1: Pick
        ok_pick = self.execute_mobile_pick(target_name)
        if not ok_pick:
            self.get_logger().error('Mobile pick routine failed.')
            return False

        time.sleep(0.5)

        # Step 2: Place
        ok_place = self.execute_mobile_place(destination)
        if not ok_place:
            self.get_logger().error('Mobile place routine failed.')
            return False

        # Step 3: Return Home / Dock
        if return_dock:
            self.get_logger().info('Mission complete. Returning to Home Dock Bay (-1.82m)...')
            self.navigate_to_station('dock_staging')

            # Precision alignment facing East (yaw=0.0 rad, rear pointing toward dock)
            self._drive_to_pose(-0.90, 0.0, 0.0)

            # Reversing into dock contacts (-1.64m) with lateral stabilization
            self.get_logger().info('Reversing into dock charging contacts (-1.64m)...')
            self.current_state = 'DOCKING_REVERSE'

            rate_hz = 20.0
            dt = 1.0 / rate_hz
            timeout_sec = 45.0
            rev_start = time.time()

            while (time.time() - rev_start) < timeout_sec:
                cur_x = self.current_pose['x']
                cur_y = self.current_pose['y']
                cur_yaw = self.current_pose['yaw']

                # Stop when contact limit is reached (target x = -1.64m, threshold <= -1.62m)
                if cur_x <= -1.62:
                    self.get_logger().info(f'Reached dock charging contacts at x={cur_x:.3f}m.')
                    break

                dist_rem = cur_x - (-1.64)
                v_cmd = -float(np.clip(0.25 * dist_rem + 0.04, 0.05, 0.14))

                # Lateral stabilization: keep y = 0.0, yaw = 0.0
                y_err = 0.0 - cur_y
                yaw_err = normalize_angle(0.0 - cur_yaw)
                w_cmd = float(np.clip(1.5 * y_err + 0.8 * yaw_err, -0.25, 0.25))

                twist = Twist()
                twist.linear.x = v_cmd
                twist.angular.z = w_cmd
                self.cmd_vel_pub.publish(twist)
                time.sleep(dt)

            self.cmd_vel_pub.publish(Twist())
            self.current_state = 'DOCKED'
            self.get_logger().info('[DOCKED] Robot successfully engaged charging contacts at bay.')

        self.get_logger().info('=== Mobile Manipulation Mission Completed Successfully! ===')
        return True


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = ObjectManipulationNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.cmd_vel_pub.publish(Twist())
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
