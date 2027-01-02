"""Calls for an application to fly a vehicle. They need the server of this package."""

import atexit
import math
import threading
import time
from typing import NamedTuple, Optional

import rclpy
from px4_ros2_sdk_interfaces.action import GoTo, Land, Rtl, Takeoff
from px4_ros2_sdk_interfaces.msg import Reason
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.task import Future


class Result(NamedTuple):
    reason: int  # Why the call has ended, a constant of Reason
    message: str  # The same for people

    @property
    def success(self) -> bool:
        return self.reason == Reason.SUCCESS


class Task:
    """A running call. The vehicle also continues if this object is not kept."""

    def __init__(self, executor, client, goal):
        self._executor = executor
        self._client = client
        self._goal_handle = None
        self._answered = threading.Event()
        self._lock = threading.Lock()
        self._result = None
        self._ended = threading.Event()
        self._distance_remaining = math.inf
        self._last_update = time.monotonic()
        if not client.wait_for_server(timeout_sec=5.0):
            self._end(Reason.NO_CONNECTION, "The server is not running")
            return
        executor.create_task(self._run, goal)
        # Otherwise the next call could overtake it, or the application could exit before it is sent
        if not self._answered.wait(5.0):
            self._end(Reason.NO_CONNECTION, "The server does not respond")
            self.cancel()  # The answer may have come just now

    def done(self) -> bool:
        # The server sends the distance 5 times per second. PX4 also waits 10 s for a ground station.
        silence = time.monotonic() - self._last_update
        if silence > 10 or not self._executor.context.ok():
            self._end(Reason.NO_CONNECTION, "The connection to the server is lost")
        return self._ended.is_set()

    def wait(self) -> Result:
        """Block until the call has ended. This also works in a callback of the node."""
        while not self.done():
            self._ended.wait(0.1)
        return self._result

    def cancel(self):
        """Stop and hold the position."""
        if self._goal_handle is not None:
            self._executor.create_task(self._goal_handle.cancel_goal_async)

    def distance_remaining(self) -> float:
        """Get the distance [m], infinite until it is known. For land it is the height above home."""
        return self._distance_remaining

    async def _run(self, goal):
        self._goal_handle = await self._client.send_goal_async(goal, self._on_feedback)
        self._last_update = time.monotonic()
        self._answered.set()
        if not self._goal_handle.accepted:
            self._end(
                Reason.NOT_ACTIVE,
                "The mode 'ROS 2 SDK' is not active in PX4. If it is listed twice, select another mode first",
            )
        elif self._ended.is_set():
            self.cancel()  # The application already knows that it failed
        else:
            result = (await self._goal_handle.get_result_async()).result
            self._end(result.reason, result.message)

    def _on_feedback(self, message):
        self._distance_remaining = message.feedback.distance_remaining
        self._last_update = time.monotonic()

    def _end(self, reason, message):
        with self._lock:
            if not self._ended.is_set():
                self._result = Result(reason, message)
                self._ended.set()


class Vehicle:
    """
    Calls to fly the vehicle.

    Each call returns as soon as the server has answered, and a new call replaces the running
    one. The communication has its own node and thread, so it does not matter whether the given
    node spins.
    """

    def __init__(self, node):
        # The name is an argument, because a launch file can rename all nodes of a process
        arguments = ["--ros-args", "-r", f"__node:={node.get_name()}_vehicle"]
        self._node = rclpy.create_node(
            "vehicle", context=node.context, cli_args=arguments, namespace=node.get_namespace()
        )
        self._takeoff_client = ActionClient(self._node, Takeoff, "takeoff")
        self._go_to_client = ActionClient(self._node, GoTo, "go_to")
        self._land_client = ActionClient(self._node, Land, "land")
        self._rtl_client = ActionClient(self._node, Rtl, "rtl")
        self._executor = SingleThreadedExecutor(context=node.context)
        self._executor.add_node(self._node)
        self._stop = Future()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()
        # Python crashes if it exits while a thread waits in rclpy
        atexit.register(self.destroy)

    def takeoff(self, height: float) -> Task:
        """Arm the vehicle if needed, take off and hold a height [m] above the current position."""
        return self._send(self._takeoff_client, Takeoff.Goal(height=float(height)))

    def go_to(self, north: float, east: float, up: float, heading: Optional[float] = None) -> Task:
        """
        Fly to a position and hold it.

        :param north, east, up: [m] from home
        :param heading: [rad] from north, clockwise. If it is None, the vehicle keeps its heading.
        """
        goal = GoTo.Goal(north=float(north), east=float(east), up=float(up))
        if heading is not None:
            goal.set_heading = True
            goal.heading = float(heading)
        return self._send(self._go_to_client, goal)

    def land(self) -> Task:
        return self._send(self._land_client, Land.Goal())

    def rtl(self) -> Task:
        return self._send(self._rtl_client, Rtl.Goal())

    def destroy(self):
        """End the communication, for an application that goes on without this object."""
        atexit.unregister(self.destroy)
        # As a task, because the executor does not notice a result from another thread on Humble. On
        # the others it could stop with handles in use, and the node would stay in the ROS graph.
        self._executor.create_task(self._stop.set_result, None)
        self._thread.join()
        for client in list(self._node.waitables):
            client.destroy()  # Otherwise the node stays in the ROS graph
        self._node.destroy_node()

    def _send(self, client, goal):
        return Task(self._executor, client, goal)

    def _spin(self):
        try:
            self._executor.spin_until_future_complete(self._stop)
        except ExternalShutdownException:
            pass
