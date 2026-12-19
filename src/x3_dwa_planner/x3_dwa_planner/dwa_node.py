"""
Dynamic Window Approach planner serving NavigateToGoal.

Same interface and benchmark rules as x3_apf_planner/apf_node.py: the
action server, topics, planner id, scan preprocessing, termination checks
(goal_tolerance, obstacle_tolerance, goal_timeout), total_distance and
zero velocity on every exit are copied from apf_node. Only the command
computation differs: x3_dwa_planner.dwa_core.dwa_step.
"""

import copy
import signal
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from x3_nav_interfaces.action import NavigateToGoal

from x3_dwa_planner.dwa_core import DWAConfig, dwa_step, scan_to_points


class DWAPlannerNode(Node):

    def __init__(self):
        super().__init__('dwa_planner_server')

        # ===== Benchmark parameters (as apf_node) =====
        self.declare_parameter('agent_name', 'agent0')
        self.declare_parameter('goal_tolerance', 0.3)
        self.declare_parameter('obstacle_tolerance', 0.21)
        self.declare_parameter('max_lin_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('goal_timeout', 60.0)

        # ===== DWA parameters =====
        # Literal defaults, equal to dwa_core.DWAConfig (test_node_defaults):
        # scripts/batch_multigoal.py reads them from this file for code_state.
        self.declare_parameter('control_rate', 10.0)        # Hz
        self.declare_parameter('horizon', 2.0)
        self.declare_parameter('sim_dt', 0.1)
        self.declare_parameter('v_samples', 11)
        self.declare_parameter('w_samples', 21)
        self.declare_parameter('lin_acc', 0.65)
        self.declare_parameter('lin_dec', 2.5)
        self.declare_parameter('ang_acc', 2.0)
        self.declare_parameter('robot_radius', 0.25)
        self.declare_parameter('safety_margin', 0.05)
        self.declare_parameter('clearance_cap', 1.5)
        self.declare_parameter('path_step', 0.05)
        self.declare_parameter('alpha', 1.0)               # heading
        self.declare_parameter('beta', 1.0)                # clearance
        self.declare_parameter('gamma', 0.5)               # velocity
        self.declare_parameter('lidar_x_offset', 0.0405)    # x3_sensors.xacro
        # The Gazebo X3 turns at about 0.63 of the commanded yaw rate (pose
        # yaw against cmd_vel, personal_hub msc_thesis notes/
        # dwa_gazebo_default_six_20261120.md); DWAConfig keeps Fox's 1.0.
        # Not measured on the real robot.
        self.declare_parameter('yaw_rate_gain', 0.63)
        self.declare_parameter('stuck_speed', 0.03)
        self.declare_parameter('stuck_clearance', 0.15)

        p = self.get_parameter
        self.agent_name = p('agent_name').value
        self.goal_tolerance = p('goal_tolerance').value
        self.obstacle_tolerance = p('obstacle_tolerance').value
        self.max_lin_vel = p('max_lin_vel').value
        self.max_angular_vel = p('max_angular_vel').value
        self.goal_timeout = p('goal_timeout').value
        self.control_rate = float(p('control_rate').value)
        self.lidar_x_offset = float(p('lidar_x_offset').value)

        self.cfg = DWAConfig(
            max_lin_vel=float(self.max_lin_vel),
            min_lin_vel=0.0,                                # forward only
            max_ang_vel=float(self.max_angular_vel),
            lin_acc=float(p('lin_acc').value),
            lin_dec=float(p('lin_dec').value),
            ang_acc=float(p('ang_acc').value),
            dt=1.0 / self.control_rate,
            horizon=float(p('horizon').value),
            sim_dt=float(p('sim_dt').value),
            v_samples=int(p('v_samples').value),
            w_samples=int(p('w_samples').value),
            robot_radius=float(p('robot_radius').value),
            safety_margin=float(p('safety_margin').value),
            clearance_cap=float(p('clearance_cap').value),
            path_step=float(p('path_step').value),
            alpha=float(p('alpha').value),
            beta=float(p('beta').value),
            gamma=float(p('gamma').value),
            yaw_rate_gain=float(p('yaw_rate_gain').value),
            stuck_speed=float(p('stuck_speed').value),
            stuck_clearance=float(p('stuck_clearance').value),
        )
        # obstacles beyond this cannot touch any candidate's checked path
        self.points_max_dist = (self.cfg.clearance_cap + self.cfg.robot_radius
                                + self.cfg.safety_margin)

        # last commanded velocity: the centre of the next dynamic window
        self._v_cmd = 0.0
        self._w_cmd = 0.0
        self._escape = 0        # stuck escape direction, dwa_step's state

        # --- State storage ---
        self.latest_odom: Odometry | None = None
        self.latest_scan: LaserScan | None = None

        # ===== Subscribers & Publisher =====
        qos = QoSProfile(depth=10,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, qos)
        self.lidar_sub = self.create_subscription(
            LaserScan, 'scan', self.lidar_callback, qos)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)

        planner_id_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._planner_id_pub = self.create_publisher(
            String, 'active_planner', planner_id_qos)
        self._planner_id_pub.publish(String(data='DWA'))

        # ===== Action server =====
        self._current_goal_handle: ServerGoalHandle | None = None
        self._action_server = ActionServer(
            self,
            NavigateToGoal,
            'navigate_to_goal',
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            execute_callback=self.execute_callback,
        )

        self.get_logger().info(
            f'dwa_planner_server started at {self.control_rate:.0f} Hz '
            f'with {self.cfg}')

    def odom_callback(self, msg: Odometry):
        self.latest_odom = msg

    def lidar_callback(self, msg: LaserScan):
        # as apf_node: rotate (-pi, pi) to (0, 2pi) so index 0 is forward,
        # and mask the rear antennae (returns at 0.20 m or less)
        ranges = np.array(msg.ranges)
        zero_idx = round(-msg.angle_min / msg.angle_increment)
        ranges_drl = np.roll(ranges, -zero_idx)
        ranges_drl[ranges_drl <= 0.20] = msg.range_max

        self.latest_scan = copy.deepcopy(msg)
        self.latest_scan.ranges = ranges_drl.tolist()

    def goal_callback(self, goal_request: NavigateToGoal):
        target: PoseStamped = goal_request.target_pose
        self.get_logger().info(
            f'New goal received at: ({target.pose.position.x: 5.3f},'
            f'{target.pose.position.y: 5.3f})')

        # Overwrite any current goal
        if (self._current_goal_handle is not None
                and self._current_goal_handle.is_active):
            self.get_logger().info('Changing the current goal.')
            try:
                self._current_goal_handle.abort()
            except Exception:
                pass
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel requested')
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle: ServerGoalHandle):
        """DWA loop while the goal is active, under apf_node's rules."""
        self._current_goal_handle = goal_handle
        target: PoseStamped = goal_handle.request.target_pose
        goal_tolerance = (getattr(goal_handle.request, 'goal_tolerance', None)
                          or self.goal_tolerance)

        result_msg = NavigateToGoal.Result()
        feedback_msg = NavigateToGoal.Feedback()

        ctrl_period = 1.0 / self.control_rate

        while (self.latest_odom is None
               or self.latest_scan is None) and rclpy.ok():
            self.get_logger().warn('Waiting for odometry and LiDAR...')
            time.sleep(ctrl_period)

        self._escape = 0
        x_prev = self.latest_odom.pose.pose.position.x
        y_prev = self.latest_odom.pose.pose.position.y
        total_distance = 0.0
        start_time = time.time()

        while rclpy.ok():
            ctrl_iter_start = time.time()

            if not goal_handle.is_active:
                self._publish_cmd(0.0, 0.0)
                result_msg.success = False
                result_msg.message = 'Goal aborted/pre-empted'
                return result_msg

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self._publish_cmd(0.0, 0.0)
                result_msg.success = False
                result_msg.message = 'Cancelled by client.'
                return result_msg

            elapsed_time = time.time() - start_time
            if elapsed_time >= self.goal_timeout:
                goal_handle.abort()
                self._publish_cmd(0.0, 0.0)
                result_msg.success = False
                result_msg.message = f'Goal timeout after {elapsed_time:.1f}s.'
                result_msg.total_distance = float(total_distance)
                self.get_logger().warn(
                    f'Goal timed out after {elapsed_time:.1f}s')
                return result_msg

            odom = self.latest_odom
            scan = self.latest_scan

            agent_pos = odom.pose.pose.position
            agent_yaw = self._yaw_from_quaternion(odom.pose.pose.orientation)
            goal_pos = target.pose.position

            dx = goal_pos.x - agent_pos.x
            dy = goal_pos.y - agent_pos.y
            d_goal = float(np.sqrt(dx**2 + dy**2))

            if d_goal <= goal_tolerance:
                self._publish_cmd(0.0, 0.0)
                goal_handle.succeed()
                result_msg.success = True
                result_msg.message = 'Goal reached.'
                result_msg.total_distance = float(total_distance)
                self.get_logger().info('Goal reached.')
                return result_msg

            min_lidar = np.min([r for r in scan.ranges if r >= 0.2])
            if min_lidar <= self.obstacle_tolerance:
                self._publish_cmd(0.0, 0.0)
                goal_handle.abort()
                result_msg.success = False
                result_msg.message = 'Obstacle hit, mission aborted.'
                result_msg.total_distance = float(total_distance)
                self.get_logger().info(
                    f'Obstacle hit with min_lidar={min_lidar: 5.3f}, '
                    'mission aborted.')
                return result_msg

            # --- DWA command ---
            c, s = np.cos(agent_yaw), np.sin(agent_yaw)
            goal_r = (c * dx + s * dy, -s * dx + c * dy)
            points = scan_to_points(
                scan.ranges, scan.angle_increment, scan.range_max,
                x_offset=self.lidar_x_offset,
                max_dist=self.points_max_dist)
            res = dwa_step(self._v_cmd, self._w_cmd, goal_r, points, self.cfg,
                           self._escape)
            self._escape = res.escape
            self._publish_cmd(res.v, res.w)

            feedback_msg.distance_to_goal = d_goal
            feedback_msg.elapsed_time = float(elapsed_time)
            feedback_msg.current_pose = odom.pose.pose
            goal_handle.publish_feedback(feedback_msg)

            x, y = agent_pos.x, agent_pos.y
            total_distance += np.sqrt((x - x_prev)**2 + (y - y_prev)**2)
            x_prev, y_prev = x, y

            ctrl_iter_remain = ctrl_period - (time.time() - ctrl_iter_start)
            if ctrl_iter_remain > 0:
                time.sleep(ctrl_iter_remain)

    def _publish_cmd(self, v: float, w: float):
        self._v_cmd, self._w_cmd = float(v), float(w)
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = f'{self.agent_name}_base_link'
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    def _yaw_from_quaternion(self, q: Quaternion) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        return float(np.arctan2(siny_cosp, cosy_cosp))


def main():
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = DWAPlannerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    stop_event = threading.Event()

    def _request_shutdown(*args):
        stop_event.set()

    signal.signal(signal.SIGINT, _request_shutdown)
    signal.signal(signal.SIGTERM, _request_shutdown)

    try:
        while rclpy.ok() and not stop_event.is_set():
            executor.spin_once(timeout_sec=0.1)
    finally:
        for _ in range(5):
            node._publish_cmd(0.0, 0.0)
            time.sleep(0.02)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
