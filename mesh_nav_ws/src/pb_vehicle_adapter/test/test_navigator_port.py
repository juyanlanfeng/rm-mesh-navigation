"""Run identical ROS action scenarios against the Python reference and C++ port.

Every interface uses a unique test namespace. No velocity is published and no
real MBF or vehicle interface is used.
"""

from collections import deque
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from mbf_msgs.action import ExePath, GetPath
from mbf_msgs.srv import CheckPath
from nav_msgs.msg import Path as RosPath
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


def pose(x, y=0.0):
    result = PoseStamped()
    result.header.frame_id = 'map'
    result.pose.position.x = float(x)
    result.pose.position.y = float(y)
    result.pose.orientation.w = 1.0
    return result


class Harness:
    def __init__(self, backend, tmp_path):
        self.context = Context()
        rclpy.init(context=self.context)
        self.prefix = '/navigator_port_' + uuid.uuid4().hex
        self.node = Node('mock_mbf', namespace=self.prefix, context=self.context)
        self.group = ReentrantCallbackGroup()
        self.states = []
        self.plans = []
        self.executions = []
        self.checks = []
        self.events = []
        self.plan_outcomes = deque()
        self.default_plan_outcome = GetPath.Result.SUCCESS
        self.check_state = CheckPath.Response.FREE
        self.send_feedback = True
        self.reject_planner = False
        self.reject_controller = False
        self.ignore_plan_cancel = False
        self.closing = threading.Event()
        self.finish_execution = threading.Event()
        self.plan_accept_seen = threading.Event()
        self.exe_accept_seen = threading.Event()
        self.cancel_seen = threading.Event()
        self.plan_accept_gate = threading.Event()
        self.exe_accept_gate = threading.Event()
        self.plan_result_gate = threading.Event()
        self.cancel_result_gate = threading.Event()
        for gate in self.gates:
            gate.set()

        def accept_plan(goal):
            self.plan_accept_seen.set()
            self.plan_accept_gate.wait(10.0)
            return GoalResponse.REJECT if self.reject_planner else GoalResponse.ACCEPT

        def accept_execution(goal):
            self.exe_accept_seen.set()
            self.exe_accept_gate.wait(10.0)
            return GoalResponse.REJECT if self.reject_controller else GoalResponse.ACCEPT

        def cancel(handle):
            self.cancel_seen.set()
            return CancelResponse.ACCEPT

        self.planner = ActionServer(
            self.node, GetPath, self.prefix + '/get_path', self.plan,
            goal_callback=accept_plan, cancel_callback=cancel, callback_group=self.group)
        self.controller = ActionServer(
            self.node, ExePath, self.prefix + '/exe_path', self.execute,
            goal_callback=accept_execution, cancel_callback=cancel, callback_group=self.group)
        self.checker = self.node.create_service(
            CheckPath, self.prefix + '/check_path', self.check, callback_group=self.group)
        self.subscription = self.node.create_subscription(
            String, self.prefix + '/meshnav_navigator/status',
            lambda msg: self.states.append(json.loads(msg.data)),
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publisher = self.node.create_publisher(PoseStamped, self.prefix + '/goal', 1)
        self.cancel_client = self.node.create_client(
            Trigger, self.prefix + '/meshnav_navigator/cancel')
        self.executor = MultiThreadedExecutor(num_threads=8, context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

        if backend == 'cpp':
            binary = os.environ.get('NAVIGATOR_CPP_EXECUTABLE') or str(
                Path(get_package_prefix('pb_vehicle_adapter')) /
                'lib/pb_vehicle_adapter/meshnav_navigator')
            command = [binary]
        else:
            command = [sys.executable, '-c',
                       'from pb_vehicle_adapter.meshnav_navigator import main; main()']
        command += ['--ros-args', '-r', '__ns:=' + self.prefix]
        parameters = {
            'goal_topic': self.prefix + '/goal',
            'get_path_action': self.prefix + '/get_path',
            'exe_path_action': self.prefix + '/exe_path',
            'check_path_service': self.prefix + '/check_path',
            'planner_frequency': 10.0,
            'pose_timeout': 0.5,
            'action_timeout': 2.0,
            'replan_patience': 1.5,
            'replan_retry_period': 0.15,
        }
        for name, value in parameters.items():
            command += ['-p', f'{name}:={value}']
        self.log_path = tmp_path / 'navigator.log'
        self.log = self.log_path.open('w')
        self.process = subprocess.Popen(command, stdout=self.log, stderr=subprocess.STDOUT)

    @property
    def gates(self):
        return (self.plan_accept_gate, self.exe_accept_gate,
                self.plan_result_gate, self.cancel_result_gate)

    def plan(self, handle):
        self.plans.append(handle.request)
        self.events.append(('plan', time.monotonic()))
        while not self.plan_result_gate.wait(0.01):
            if handle.is_cancel_requested and not self.ignore_plan_cancel:
                break
        result = GetPath.Result()
        if handle.is_cancel_requested and not self.ignore_plan_cancel:
            result.outcome = GetPath.Result.CANCELED
            handle.canceled()
            return result
        result.outcome = (self.plan_outcomes.popleft() if self.plan_outcomes
                          else self.default_plan_outcome)
        if result.outcome == GetPath.Result.SUCCESS:
            result.path = RosPath()
            result.path.header.frame_id = 'map'
            result.path.poses = [pose(x) for x in range(5)] + [handle.request.target_pose]
            result.cost = 4.0
            handle.succeed()
        else:
            handle.abort()
        return result

    def execute(self, handle):
        self.executions.append(handle.request)
        self.events.append(('execute', time.monotonic()))
        result = ExePath.Result()
        while not self.closing.is_set():
            if handle.is_cancel_requested:
                self.cancel_result_gate.wait(10.0)
                result.outcome = ExePath.Result.CANCELED
                self.events.append(('execution_canceled', time.monotonic()))
                handle.canceled()
                return result
            if self.finish_execution.is_set():
                result.outcome = ExePath.Result.SUCCESS
                result.dist_to_goal = 0.0
                handle.succeed()
                return result
            if self.send_feedback:
                feedback = ExePath.Feedback()
                feedback.current_pose = pose(2.5, 0.2)
                feedback.dist_to_goal = 7.5
                handle.publish_feedback(feedback)
            self.closing.wait(0.02)
        result.outcome = ExePath.Result.STOPPED
        handle.abort()
        return result

    def check(self, request, response):
        self.checks.append(request)
        response.state = self.check_state
        response.last_checked = 1
        return response

    def wait(self, predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            if self.process.poll() is not None:
                break
            time.sleep(0.01)
        pytest.fail(f'Timed out. States: {self.states}\n{self.log_path.read_text()}')

    def state(self, name):
        return any(item['state'] == name for item in self.states)

    def goal(self, x=10.0):
        self.wait(lambda: self.publisher.get_subscription_count() > 0)
        self.publisher.publish(pose(x))

    def cancel(self):
        self.wait(self.cancel_client.service_is_ready)
        future = self.cancel_client.call_async(Trigger.Request())
        self.wait(future.done)
        assert future.result().success

    def close(self):
        self.closing.set()
        for gate in self.gates:
            gate.set()
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5.0)
        self.executor.shutdown(timeout_sec=5.0)
        self.thread.join(timeout=5.0)
        self.planner.destroy()
        self.controller.destroy()
        self.node.destroy_node()
        self.context.shutdown()
        self.log.close()


@pytest.fixture(params=['cpp', 'python'])
def nav(request, tmp_path):
    harness = Harness(request.param, tmp_path)
    try:
        harness.wait(lambda: harness.state('idle'))
        yield harness
    finally:
        harness.close()


def test_free_route_retains_plan_trims_passed_path_and_succeeds(nav):
    nav.goal()
    nav.wait(lambda: len(nav.checks) >= 4)
    assert len(nav.plans) == len(nav.executions) == 1
    assert not nav.plans[0].use_start_pose
    assert nav.plans[0].planner == 'mesh_planner'
    assert nav.executions[0].controller == 'mesh_controller'
    check = nav.checks[-1]
    assert check.path_cells_only
    assert check.costmap == CheckPath.Request.GLOBAL_COSTMAP
    assert check.return_on == CheckPath.Response.LETHAL
    assert check.path.poses[0].pose.position.y == pytest.approx(0.2)
    assert check.path.poses[1].pose.position.x == pytest.approx(2.5)
    assert check.path.poses[1].pose.position.y == pytest.approx(0.0)
    assert all(p.pose.position.x >= 2.5 for p in check.path.poses)
    nav.finish_execution.set()
    nav.wait(lambda: nav.state('succeeded'))
    time.sleep(0.15)
    assert nav.states[-1]['state'] == 'succeeded'
    assert nav.states[-1]['plans'] == 1


def test_blocked_route_drains_execution_then_retries_temporary_no_path(nav):
    nav.goal()
    nav.wait(lambda: len(nav.checks) >= 1)
    nav.cancel_result_gate.clear()
    nav.plan_outcomes.extend([GetPath.Result.NO_PATH_FOUND, GetPath.Result.SUCCESS])
    nav.check_state = CheckPath.Response.LETHAL
    nav.wait(nav.cancel_seen.is_set)
    time.sleep(0.2)
    assert len(nav.plans) == 1  # No plan while old execution still exists.
    nav.check_state = CheckPath.Response.FREE
    nav.cancel_result_gate.set()
    nav.wait(lambda: len(nav.executions) == 2)
    assert nav.state('waiting_for_path')
    assert not nav.state('failed')
    plan_times = [t for event, t in nav.events if event == 'plan']
    stopped_at = next(t for event, t in nav.events if event == 'execution_canceled')
    assert stopped_at < plan_times[1]
    assert plan_times[2] - plan_times[1] >= 0.14
    assert all(goal.target_pose.pose.position.x == 10.0 for goal in nav.plans)
    nav.cancel()
    nav.wait(lambda: nav.state('canceled'))


@pytest.mark.parametrize('action', ['planner', 'controller'])
def test_cancel_before_goal_acceptance_cancels_late_handle(nav, action):
    if action == 'planner':
        gate, seen = nav.plan_accept_gate, nav.plan_accept_seen
        nav.plan_result_gate.clear()
    else:
        gate, seen = nav.exe_accept_gate, nav.exe_accept_seen
    gate.clear()
    nav.goal()
    nav.wait(seen.is_set)
    nav.cancel()
    assert not nav.state('canceled')
    gate.set()
    nav.wait(nav.cancel_seen.is_set)
    nav.wait(lambda: nav.state('canceled'))
    assert not nav.state('failed')
    if action == 'planner':
        assert not nav.executions


def test_new_goal_discards_late_successful_old_plan(nav):
    nav.plan_result_gate.clear()
    nav.ignore_plan_cancel = True
    nav.goal(10.0)
    nav.wait(lambda: len(nav.plans) == 1)
    nav.goal(20.0)
    nav.wait(nav.cancel_seen.is_set)
    nav.plan_result_gate.set()
    nav.wait(lambda: len(nav.executions) == 1)
    assert len(nav.plans) == 2
    assert nav.executions[0].path.poses[-1].pose.position.x == 20.0
    nav.finish_execution.set()
    nav.wait(lambda: nav.state('succeeded'))


@pytest.mark.parametrize('reason', ['unknown_cost', 'stale_pose'])
def test_unknown_cost_or_stale_feedback_stops_without_replanning(nav, reason):
    nav.goal()
    nav.wait(lambda: len(nav.checks) >= 1)
    if reason == 'unknown_cost':
        nav.check_state = CheckPath.Response.UNKNOWN
    else:
        nav.send_feedback = False
    nav.wait(lambda: nav.state('failed'))
    nav.wait(lambda: any(event == 'execution_canceled' for event, _ in nav.events))
    assert len(nav.plans) == 1


def test_initial_no_path_is_terminal(nav):
    nav.default_plan_outcome = GetPath.Result.NO_PATH_FOUND
    nav.goal()
    nav.wait(lambda: nav.state('failed'))
    time.sleep(0.2)
    assert len(nav.plans) == 1
    assert not nav.executions
    assert not nav.state('waiting_for_path')


def test_blocked_replanning_stops_at_patience_deadline(nav):
    nav.goal()
    nav.wait(lambda: len(nav.checks) >= 1)
    nav.default_plan_outcome = GetPath.Result.NO_PATH_FOUND
    nav.check_state = CheckPath.Response.LETHAL
    nav.wait(lambda: nav.state('waiting_for_path'))
    nav.wait(lambda: nav.state('failed'))
    assert 'replan_patience' in nav.states[-1]['message']
    count = len(nav.plans)
    time.sleep(0.25)
    assert len(nav.plans) == count
    assert len(nav.executions) == 1


@pytest.mark.parametrize('action', ['planner', 'controller'])
def test_rejected_action_fails(nav, action):
    if action == 'planner':
        nav.reject_planner = True
    else:
        nav.reject_controller = True
    nav.goal()
    nav.wait(lambda: nav.state('failed'))
    assert 'rejected' in nav.states[-1]['message']
    assert not nav.executions
