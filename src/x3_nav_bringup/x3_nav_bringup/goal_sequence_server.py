import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.action.client import ClientGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor       # to prevent blocking code while navigating to the goal
from rcl_interfaces.srv import GetParameters

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from x3_nav_interfaces.action import NavigateToGoal, NavigateToGoalSequence
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import TwistStamped, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from x3_nav_bringup.code_state import code_state

import os, json
import time
from datetime import datetime
import numpy as np
import signal
import threading

class GoalSequenceServer(Node):
    '''
    Accepts a NavigateToGoalSequence action containing a list of waypoints and
    dispatches each waypoint sequentially to the drl_policy policy_node server
    using the NavigateToGoal action
    '''

    def __init__(self):
        super().__init__('goal_sequence_server')

        # ===== ROS Parameters =====
        self.declare_parameter('agent_name', 'agent0')
        self.declare_parameter('planner_choice', 'drl')        # choices - drl/apf/dwa

        self.agent_name         = self.get_parameter('agent_name').value
        self.planner_choice     = self.get_parameter('planner_choice').value
        self._nav_planner_name  = None

        # ===== Callback & Action Server/Client =====
        # this callback group allows the action client's callbacks to fire while
        # the execute_callback co-routine is awaiting
        self._callback_group = ReentrantCallbackGroup()

        self._sequence_server = ActionServer(
            self,
            NavigateToGoalSequence,
            'navigate_goal_sequence',
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            execute_callback=self._execute_callback,
            callback_group=self._callback_group
        )

        self._nav_client = ActionClient(
            self,
            NavigateToGoal,
            'navigate_to_goal',
            callback_group=self._callback_group
        )

        # Fetch current active planner
        planner_id_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self._planner_id_sub = self.create_subscription(String, 'active_planner', self._planner_id_callback, planner_id_qos)
        self._planner_config = None
        self._config_sub = self.create_subscription(String, 'planner_config', self._planner_config_callback, planner_id_qos)

        # Subscribe to the commanded velocity actually sent to the robot,
        # published by whichever planner (DRL/APF) is currently active.
        self._cmd_vel_sub = self.create_subscription(TwistStamped, f'cmd_vel', self._cmd_vel_callback, 10)

        # Subscribe to the wheel velocity executed by the robot: the Rosmaster driver's vel_raw
        # on hardware, odom_to_vel_raw_node's copy of the wheel_odom twist in Gazebo
        self._vel_raw_sub = self.create_subscription(TwistStamped, f'vel_raw', self._vel_raw_callback, 10)

        # Subscribe to camera-based ground truth odometry (only available on physical system)
        self._camera_odom_sub = self.create_subscription(Odometry, f'odom_camera', self._camera_odom_callback, 10)

        # Service server to save the trajectory from previous run
        self._save_srv = self.create_service(Trigger, 'save_path', self._save_callback)

        self._pose_buffer = []          # clear the pose trajectory to store upcoming poses
        self._gt_pose_buffer = []       # ground truth pose estimation from ceiling camera tracker (if available)
        self._cmd_vel_buffer = []       # clear the velocity trajectory to store upcoming cmd_vel
        self._actual_vel_buffer = []    # clear the executed velocity trajectory
        self._elapsed_time = 0.0
        self._total_distance = 0.0
        self._last_result = {}          # waypoints_completed, success, message of the last sequence
        self._goal_results = []         # per goal: index, success, the policy node's message (decision-time distance)

        # Duration without logging velocities after goal send to avoid acceleration spike
        self._settle_until = 0.0
        self._settle_duration = 0.05

        self.get_logger().info('Goal sequence server ready')

        self.get_logger().info('Waiting for navigation policy server...')
        self._nav_client.wait_for_server()
        self.get_logger().info('Got it')
    
    def _goal_callback(self, goal_request: NavigateToGoalSequence.Goal):
        '''
        Activated whenever a goal is sent to this server, then decide whether
        to reject the goal (due to errors in the request) or accept
        '''
        n = len(goal_request.waypoints)
        self._path_name = goal_request.path_name

        if n == 0:
            self.get_logger().warn('Received empty goal lists - rejecting')
            return GoalResponse.REJECT
        self.get_logger().info(f'Accepting sequence of {n} goal(s)')
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        self.get_logger().info('Goal sequence navigation cancel requested!')
        return CancelResponse.ACCEPT
    
    async def _execute_callback(self, seq_goal_handle: ServerGoalHandle):
        '''
        Iterate through the list of waypoints, send a NavigateToGoal action
        to the DRL policy node action server for each waypoint and wait for 
        the result
        '''

        # Reset buffers
        self._goal_results = []
        self._pose_buffer = []       
        self._gt_pose_buffer = []    
        self._cmd_vel_buffer = []    
        self._actual_vel_buffer = [] 

        request                 = seq_goal_handle.request
        waypoints: PoseStamped  = request.waypoints
        tolerance: float        = request.goal_tolerance
        stop_on_fail: bool      = request.stop_on_failure
        total                   = len(waypoints)

        self.tolerance = tolerance
        self.stop_on_fail = stop_on_fail

        feedback_msg    = NavigateToGoalSequence.Feedback()
        feedback_msg.total_waypoints = total
        result_msg      = NavigateToGoalSequence.Result()
        result_msg.total_distance = 0.0
        result_msg.waypoints_completed = 0
        self._total_distance = 0.0

        start = time.time()
        self._start_time = start

        self.get_logger().info(f"Start time: {self._start_time}")

        # --- Check action server availability ---
        if not self._nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('navigate_to_goal action server not available')
            seq_goal_handle.abort()
            result_msg.success = False
            result_msg.message = 'DRL policy server unavailable'

        # --- Iterate through waypoints and send to action server ---
        for idx, waypoint in enumerate(waypoints):
            # --- Check for cancellation on the goal handle (once per waypoint)---
            if seq_goal_handle.is_cancel_requested:
                seq_goal_handle.canceled()
                result_msg.success = False
                result_msg.message = f'Cancelled before reaching waypoint {idx}'
                return self._finish(result_msg, total)

            self.get_logger().info(
                f'Navigating to waypoint {idx + 1: 2d}/{total: 2d}: '
                f'({waypoint.pose.position.x:5.2f}, {waypoint.pose.position.y:5.2f})'
            )

            # --- Create the single-goal request ---
            nav_goal = NavigateToGoal.Goal()
            nav_goal.target_pose = waypoint
            nav_goal.goal_tolerance = tolerance

            send_goal_future = await self._nav_client.send_goal_async(
                nav_goal,
                feedback_callback=lambda fb, i=idx: self._relay_feedback(fb, seq_goal_handle, i, total, feedback_msg)
            )

            nav_goal_handle: ClientGoalHandle = send_goal_future

            self._settle_until = (time.time() - self._start_time) + self._settle_duration

            # --- Check for goal acceptance ---
            if not nav_goal_handle.accepted:
                self.get_logger().warn(f'Waypoint {idx + 1} rejected by the policy node')

                if stop_on_fail:
                    self._elapsed_time = time.time() - start
                    seq_goal_handle.abort()
                    result_msg.success = False
                    result_msg.message = f'Waypoint {idx + 1} rejected'
                    return self._finish(result_msg, total)
                continue    # skip to the next waypoint

            # --- Wait for the current goal to finish ---
            result_future   = await nav_goal_handle.get_result_async()
            nav_result      = result_future.result
            self._elapsed_time = time.time() - start
            result_msg.total_distance += nav_result.total_distance
            self._goal_results.append(dict(goal=idx + 1, success=bool(nav_result.success), message=nav_result.message))
            self._total_distance = result_msg.total_distance

            # --- Check for navigation success (1 goal) --- 
            if nav_result.success:
                result_msg.waypoints_completed += 1
                self.get_logger().info(f'Waypoint {idx + 1}/{total} reached.')
            else:
                self.get_logger().warn(f'Waypoint {idx + 1}/{total} failed: {nav_result.message}')
                if stop_on_fail:
                    seq_goal_handle.abort()
                    result_msg.success = False
                    result_msg.message = f'Stopped at waypoint {idx + 1}: {nav_result.message}'
                    return self._finish(result_msg, total)
            
        self.get_logger().info(f"Elapsed time: {self._elapsed_time}")

        # --- Check if all waypoints done (all goals) ---
        all_waypoints = result_msg.waypoints_completed == total
        seq_goal_handle.succeed()
        result_msg.success = all_waypoints
        result_msg.message = 'All waypoints completed' if all_waypoints else f'Completed {result_msg.waypoints_completed}/{total} waypoints.'
        return self._finish(result_msg, total)

    def _finish(self, result_msg, total):
        '''Remember the outcome of the sequence so _save_callback can write it into the JSON.'''
        self._last_result = dict(waypoints_completed=int(result_msg.waypoints_completed), total_waypoints=int(total),
                                 success=bool(result_msg.success), message=result_msg.message)
        return result_msg

    def _planner_config_callback(self, msg: String):
        self._planner_config = msg.data

    def _relay_feedback(self, 
                        nav_feedback_handle,
                        seq_goal_handle: ServerGoalHandle,
                        current_idx: int,
                        total: int,
                        feedback_msg: NavigateToGoalSequence.Feedback
    ):
        '''
        Forward feedback from the DRL policy action server to the sequence
        caller
        '''
        
        feedback_msg.current_waypoint = current_idx
        feedback_msg.total_waypoints = total
        feedback_msg.elapsed_time = float(time.time() - self._start_time)

        # Extract from the policy node's NavigateToGoal action feedback
        fb = nav_feedback_handle.feedback
        feedback_msg.distance_to_current_goal = fb.distance_to_goal
        feedback_msg.current_pose = fb.current_pose

        seq_goal_handle.publish_feedback(feedback_msg)

        self._pose_buffer.append({
            "t": round(feedback_msg.elapsed_time, 4),
            "x": round(fb.current_pose.position.x, 3),
            "y": round(fb.current_pose.position.y, 3),
            "yaw": round(self._yaw_from_quaternion(fb.current_pose.orientation), 3),
        })

    def _cmd_vel_callback(self, msg: TwistStamped):
        '''
        Logs every commanded velocity sample as published by whichever planner
        (DRL/APF) is currently active.
        '''
        # Only log while a sequence is actively navigating
        if not hasattr(self, '_start_time'):
            return

        t = time.time() - self._start_time
        if t < self._settle_until:
            return          # skip samples after waypoint transition
        
        self._cmd_vel_buffer.append({
            "t":    round(t, 4),
            "vx":   round(msg.twist.linear.x, 3),
            "vyaw": round(msg.twist.angular.z, 3),
        })

    def _vel_raw_callback(self, msg: TwistStamped):
        '''
        Logs the velocity actually executed by the robot, derived from the wheel
        encoders (the Rosmaster driver on hardware, diff_drive_controller in Gazebo;
        pre-EKF, so it reflects real motor/wheel behavior rather than a smoothed
        state estimate).
        '''
        # Only log while a sequence is actively navigating
        if not hasattr(self, '_start_time'):
            return
 
        t = time.time() - self._start_time
        if t < self._settle_until:
            return          # skip samples after waypoint transition
 
        self._actual_vel_buffer.append({
            "t":    round(t, 4),
            "vx":   round(msg.twist.linear.x, 3),
            "vyaw": round(msg.twist.angular.z, 3),
        })

    def _camera_odom_callback(self, msg: Odometry):
        # Only log while a sequence is actively navigating
        if not hasattr(self, '_start_time'):
            return
    
        t = time.time() - self._start_time
        if t < self._settle_until:
            return          # skip samples after waypoint transition
    
        self._gt_pose_buffer.append({
            "t":    round(t, 4),
            "x":    round(msg.pose.pose.position.x, 3),
            "y":    round(msg.pose.pose.position.y, 3),
            "yaw":  round(self._yaw_from_quaternion(msg.pose.pose.orientation), 3),   # radians (files before 2026-10-28 hold orientation.z)
        })

    def _planner_id_callback(self, msg: String):
        if msg.data != self._nav_planner_name:
            self.get_logger().info(f'Detected active planner: {msg.data}')
        self._nav_planner_name = msg.data

    def _save_callback(self, request: Trigger.Request, response: Trigger.Response):
        '''
        Example usage of this service
        > ros2 service call /save_path std_srvs/srv/Trigger
        '''
        ws_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..','..'))
        save_dir = os.path.join(ws_dir, 'scripts', 'recorded_paths', f'{self._nav_planner_name}')
        os.makedirs(save_dir, exist_ok=True)
        formatted_time = datetime.now().strftime("%d%m%y_%H%M")
        record_path_name = f"{self._path_name}_{formatted_time}.json"
        save_path = os.path.join(save_dir, record_path_name)

        data = {
            "planner_name":     self._nav_planner_name,
            "path_name":        self._path_name,
            "goal_tolerance":   getattr(self, "tolerance", None),
            "stop_on_fail":     getattr(self, "stop_on_fail", None),
            "elapsed_time":     self._elapsed_time,
            "total_distance":   self._total_distance,
            "poses":            self._pose_buffer,
            "poses_gt":         self._gt_pose_buffer,
            "velocities":       self._cmd_vel_buffer,
            "actual_velocities": self._actual_vel_buffer,
            # added 2026-10-28: the online outcome and the settings of the run (older files have none of these)
            "result":           self._last_result,
            "goal_results":     self._goal_results,
            "planner_config":   json.loads(self._planner_config) if self._planner_config else None,
            "code":             self._code_hash(ws_dir),     # git hash; +dirty:<diff hash> when src/ differs from HEAD
            "gt_yaw_unit":      "rad",
        }
        
        with open(save_path, 'w') as f:
            json.dump(data, f, indent=2)
        
        response.success = True
        response.message  = f"Saved {len(self._pose_buffer)} poses, "
        response.message += f"{len(self._gt_pose_buffer)} camera-based poses, "
        response.message += f"{len(self._cmd_vel_buffer)} cmd_vel, and "
        response.message += f"{len(self._actual_vel_buffer)} actual vel to {save_path}"
        self.get_logger().info(response.message)
        return response
    
    @staticmethod
    def _code_hash(ws_dir):
        return code_state(ws_dir)      # hash, or hash+dirty:<diff hash> when src/ has uncommitted changes

    def _yaw_from_quaternion(self, q: Quaternion) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        return float(np.arctan2(siny_cosp, cosy_cosp, dtype=np.float32))

def main():
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = GoalSequenceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    stop_event = threading.Event()

    def _request_shutdown(*args):
        stop_event.set()

    # catch sigterm from GUI:
    signal.signal(signal.SIGINT, _request_shutdown)     # from Ctrl+C in the terminal
    signal.signal(signal.SIGTERM, _request_shutdown)    # from OS PID kill commands

    try:
        while rclpy.ok() and not stop_event.is_set():
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()