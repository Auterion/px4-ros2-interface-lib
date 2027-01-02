import subprocess
import sys
import threading
import time

import pytest
import rclpy
from px4_ros2_sdk import Reason, Vehicle
from px4_ros2_sdk_interfaces.action import GoTo
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor


class Server:
    """Only has go_to. A goal is done after up seconds, or it is canceled."""

    def __init__(self):
        self.response = GoalResponse.ACCEPT
        self.answer_delay = 0
        self.send_feedback = True
        self.was_canceled = False
        self._node = rclpy.create_node("server")
        self._server = ActionServer(
            self._node,
            GoTo,
            "go_to",
            self._execute,
            goal_callback=self._answer,
            cancel_callback=lambda goal_handle: CancelResponse.ACCEPT,
        )
        self._stop = threading.Event()
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def destroy(self):
        self._stop.set()
        self._executor.shutdown()
        self._thread.join()
        self._server.destroy()
        self._node.destroy_node()

    def _answer(self, goal):
        time.sleep(self.answer_delay)
        return self.response

    def _execute(self, goal_handle):
        end = time.monotonic() + goal_handle.request.up
        while time.monotonic() < end and rclpy.ok():
            if self._stop.is_set():
                goal_handle.abort()
                return GoTo.Result(reason=Reason.NO_CONNECTION)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.was_canceled = True
                return GoTo.Result(reason=Reason.CANCELED)
            if self.send_feedback:
                goal_handle.publish_feedback(GoTo.Feedback(distance_remaining=12.5))
            time.sleep(0.01)
        goal_handle.succeed()
        return GoTo.Result(reason=Reason.SUCCESS, message=str(goal_handle.request.heading))

    def _spin(self):
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass


def wait_for(condition):
    end = time.monotonic() + 3
    while not condition() and time.monotonic() < end:
        time.sleep(0.01)
    return condition()


@pytest.fixture
def node():
    rclpy.init()
    test_node = rclpy.create_node("test_node")
    yield test_node
    test_node.destroy_node()
    rclpy.try_shutdown()


@pytest.fixture
def server(node):
    action_server = Server()
    yield action_server
    action_server.destroy()


@pytest.fixture
def vehicle(node):
    vehicle = Vehicle(node)
    yield vehicle
    vehicle.destroy()


def test_wait_in_callback(node, server, vehicle):
    results = []
    node.create_timer(0.1, lambda: results.append(vehicle.go_to(1, 2, 0, heading=0.5).wait()))
    end = time.monotonic() + 5
    while not results and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    assert results == [(Reason.SUCCESS, "0.5")]


def test_cancel(server, vehicle):
    task = vehicle.go_to(0, 0, 60)
    assert wait_for(lambda: task.distance_remaining() == 12.5)
    assert not task.done()
    task.cancel()
    assert task.wait().reason == Reason.CANCELED


def test_rejected(server, vehicle):
    server.response = GoalResponse.REJECT
    assert vehicle.go_to(0, 0, 0).wait().reason == Reason.NOT_ACTIVE


def test_late_answer(server, vehicle):
    server.answer_delay = 6
    task = vehicle.go_to(0, 0, 60)
    assert task.wait().reason == Reason.NO_CONNECTION
    assert wait_for(lambda: server.was_canceled)
    assert task.wait().reason == Reason.NO_CONNECTION


def test_no_feedback(server, vehicle):
    server.send_feedback = False
    task = vehicle.go_to(0, 0, 12)
    time.sleep(8)
    assert not task.done()
    assert task.wait().reason == Reason.NO_CONNECTION
    time.sleep(3)  # The goal succeeds, but the application already knows a reason
    assert task.wait().reason == Reason.NO_CONNECTION


def test_no_server(vehicle):
    assert vehicle.land().wait().reason == Reason.NO_CONNECTION


def test_destroy(node):
    vehicle = Vehicle(node)
    assert wait_for(lambda: "test_node_vehicle" in node.get_node_names())
    vehicle.destroy()
    assert wait_for(lambda: "test_node_vehicle" not in node.get_node_names())


def test_exit():
    program = """
import rclpy
from px4_ros2_sdk import Vehicle

rclpy.init()
vehicle = Vehicle(rclpy.create_node("test_node"))
"""
    assert subprocess.run([sys.executable, "-c", program], timeout=20).returncode == 0


def test_shutdown(server):
    # Only shut down the client. The server still has a pending goal.
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("client", context=context)
    vehicle = Vehicle(node)
    try:
        task = vehicle.go_to(0, 0, 60)
        assert wait_for(lambda: task.distance_remaining() == 12.5)
        assert not task.done()
        rclpy.shutdown(context=context)
        assert task.wait().reason == Reason.NO_CONNECTION
    finally:
        vehicle.destroy()
        node.destroy_node()
        rclpy.try_shutdown(context=context)
