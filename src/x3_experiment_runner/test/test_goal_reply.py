# Real action client and server, no Gazebo. A server that is never spun never answers a goal.
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from x3_experiment_runner.trial_orchestrator import TrialConfig, TrialOrchestrator
from x3_nav_interfaces.action import NavigateToGoal


def succeed(goal_handle):
    goal_handle.succeed()
    return NavigateToGoal.Result(success=True)


@pytest.fixture
def ros():
    rclpy.init(domain_id=77)
    yield
    rclpy.shutdown()


@pytest.mark.parametrize('answers_from', [None, 2])
def test_unanswered_goal(ros, tmp_path, answers_from):
    node = TrialOrchestrator(TrialConfig(
        world_name='world_1', planner='APF', output_dir=str(tmp_path), goal_reply_timeout_s=1.0))
    server_node = rclpy.create_node('fake_planner')
    server = ActionServer(server_node, NavigateToGoal, '/agent0/navigate_to_goal', succeed)
    executor = SingleThreadedExecutor()
    executor.add_node(server_node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    resets = []

    def reset():  # stands in for the teleport and the node restarts
        resets.append(1)
        if len(resets) == answers_from:
            spinner.start()
        assert node._nav_client.wait_for_server(timeout_sec=5.0)

    node.reset_scene_for_next_trial = reset
    try:
        if answers_from is None:
            with pytest.raises(RuntimeError, match='never replied'):
                node.run_goal(0, 1, {'x': 1.0, 'y': 0.0})
            assert len(resets) == 3
        else:
            assert node.run_goal(0, 1, {'x': 1.0, 'y': 0.0}).success
            assert len(resets) == 2
    finally:
        executor.shutdown()
        server.destroy()
        server_node.destroy_node()
        node.destroy_node()


def test_goal_that_never_finishes_is_recorded_as_failed(ros, tmp_path):
    # goal_timeout_s is offset by the runner's 10 s margin, so the result wait here is 1 s
    node = TrialOrchestrator(TrialConfig(
        world_name='world_1', planner='APF', output_dir=str(tmp_path), goal_timeout_s=-9.0))
    server_node = rclpy.create_node('fake_planner')
    server = ActionServer(server_node, NavigateToGoal, '/agent0/navigate_to_goal',
                          lambda goal_handle: time.sleep(3.0) or succeed(goal_handle))
    executor = SingleThreadedExecutor()
    executor.add_node(server_node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        assert node._nav_client.wait_for_server(timeout_sec=5.0)
        result = node.run_single_trial(0, 1.0, 0.0)
        assert result.failure_reason == 'action_request_unfinished' and not result.success
    finally:
        executor.shutdown()
        server.destroy()
        server_node.destroy_node()
        node.destroy_node()
