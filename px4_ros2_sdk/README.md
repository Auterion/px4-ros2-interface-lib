# PX4 ROS 2 SDK

A ROS 2 application can fly a PX4 multicopter with four calls. This example flies 10 m north and back, then lands.

```python
import rclpy
from px4_ros2_sdk import Vehicle

rclpy.init()
vehicle = Vehicle(rclpy.create_node("my_app"))

if (
    vehicle.takeoff(5).wait().success
    and vehicle.go_to(north=10, east=0, up=5).wait().success
    and vehicle.go_to(north=0, east=0, up=5).wait().success
):
    print(vehicle.land().wait())
```

A server on the companion computer registers a PX4 flight mode named `ROS 2 SDK`. It has only flown in simulation. If a call fails, check the vehicle state before deciding what to do next. Ending the application does not land the vehicle.

It only acts while the pilot has this mode selected. Then any ROS 2 program on any computer in the network can start the motors, also right after a `land`, so [keep it local](https://docs.px4.io/main/en/middleware/uxrce_dds.html#architecture). After a landing or a disarm by the pilot or a failsafe, the server does not start them. The pilot then has to select another mode and this one again, or arm by hand.

To take over, move a stick quickly, or select another mode, for example Hold. Before anybody goes near the vehicle, select another mode and disarm it.

If the server stops in flight, PX4 finishes a `takeoff`, `land` or `rtl`. Otherwise it starts Return by default and climbs first, also under a roof. The kill switch and PX4's failsafes work as in every mode.

## Try it

Start PX4 (`main`) in the simulator, the DDS agent and QGroundControl, and build this repository with ROS 2 Humble, Jazzy or Lyrical, as described in the [PX4 docs](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface.html#installation-and-first-test). For a real vehicle, [connect it](https://docs.px4.io/main/en/middleware/uxrce_dds.html), put Hold on a switch of the radio, set the return height, and let the computer set its clock first. If the clock is set back in flight, `go_to` stands still for that long.
Source the workspace and start the server:

```sh
ros2 run px4_ros2_sdk server
```

If it ends with `Registration failed`, the vehicle is armed, PX4 or the agent is not running, or `px4_msgs` does not match the firmware.
When it prints `Ready`, select the mode `ROS 2 SDK` in QGroundControl.

Run the script above in a second terminal, or use the command line:

```sh
ros2 action send_goal /takeoff px4_ros2_sdk_interfaces/action/Takeoff "{height: 5}"
ros2 action send_goal /go_to px4_ros2_sdk_interfaces/action/GoTo "{north: 10, up: 5}"
ros2 action send_goal /land px4_ros2_sdk_interfaces/action/Land "{}"
```

## What it can do

| Name | |
| --- | --- |
| `takeoff` | Arms the vehicle if needed, takes off and holds the position. `height` is in meters above the current position. It needs a global position, for example from GNSS. |
| `go_to` | Flies to a position and holds it. It flies straight, at the PX4 cruise speed, 5 m/s by default, and does not know the ground or obstacles. `north`, `east` and `up` are in meters from home. That is where the vehicle was last armed, or the place that was set by hand. `up` has to be positive, so it cannot fly below home. `heading` is in radians from north, clockwise, in an action with `set_heading: true`. Without it, the vehicle keeps its heading. |
| `land` | Lands at the current position. |
| `rtl` | Returns and lands, with the Return mode of PX4. It climbs to the return height first, at most 60 m by default. |

These are ROS 2 actions, so C++ programs and behavior trees can use them directly.
`land` and `rtl` succeed when PX4 has disarmed the vehicle, or 10 s after the landing with the motors still running, see `message`.
A new goal replaces the running one. When a goal is canceled, the vehicle stops and holds the position. A takeoff that is canceled below 1 m lands, or disarms on the ground.
The feedback is the distance that is left, for `land` the height above home. After 10 s without feedback the client reports `NO_CONNECTION`.

## C++ and Python

Link your C++ target with `px4_ros2_sdk::px4_ros2_sdk`. With an existing ROS 2 node, the same trip looks like this.

```cpp
#include <px4_ros2_sdk/vehicle.hpp>

void fly(rclcpp::Node& node)
{
  px4_ros2_sdk::Vehicle vehicle(node);
  if (vehicle.takeoff(5.f).wait().success() && vehicle.goTo(10.f, 0.f, 5.f).wait().success() &&
      vehicle.goTo(0.f, 0.f, 5.f).wait().success()) {
    vehicle.land().wait();
  }
}
```

In both languages each call returns a `Task` with `wait()`, `done()` and `cancel()`. The remaining distance is available as `distanceRemaining()` in C++ and `distance_remaining()` in Python. Before the first feedback it is infinite.
Your node does not have to spin, and `wait()` also works in a callback.
In Python, Ctrl-C normally shuts down ROS 2 before the application can call `land()`. To handle Ctrl-C in the application, use `rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)`.

## How a goal ends

Use `result.success()` in C++ or `result.success` in Python. Both results have a `reason` from [Reason.msg](../px4_ros2_sdk_interfaces/msg/Reason.msg) and a `message` with details.

| Reason | |
| --- | --- |
| `PILOT` | The pilot has taken over, or has to select the mode again, see above. |
| `FAILSAFE` | When the failsafe clears in flight, PX4 finishes a landing or return. After a `takeoff` it first climbs `MIS_TAKEOFF_ALT` more, 2.5 m by default. Otherwise the vehicle holds its position. The server accepts goals again without the pilot. |
| `DISARMED` | After that `takeoff` ends with `PILOT`, until the pilot has selected the mode again. |
| `REFUSED` | The message says why. If it starts with `PX4 refused to`, QGroundControl shows the reason. |
| `NOT_ACTIVE` | Another mode is selected, or a failsafe is active. An action goal is rejected then. |
| `NO_CONNECTION` | The server or PX4 did not answer in time. The vehicle may still be armed or finish the goal. Check its state before sending another command. |

If the application stops, the vehicle finishes the goal and does not land on its own. Ctrl-C in `ros2 action send_goal` cancels the goal, even a landing.
If the server has crashed, or has ended after a break in the link to PX4, select another mode before you start it again. Otherwise the mode is listed twice, and the selected entry cannot fly.

## Several vehicles

Start a server for each vehicle in the [namespace of that vehicle](https://docs.px4.io/main/en/ros2/multi_vehicle.html), and the application too:

```sh
ros2 run px4_ros2_sdk server --ros-args -r __ns:=/uav_1
```

## When to use the library

To write a mode, send other setpoints or set speed limits, and for other vehicle types, use the [library](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface.html).
