# Motor Control

This package provides `motor_endpoint`, which connects ROS 2 motor commands to the cart's Arduino over a serial port. The launch file is `motor.launch.py`.

## Run

Build and source the workspace as described in the [root README](../README.md#local-ros-build), connect the cart over USB, then start the endpoint:

```bash
ros2 launch motor_control motor.launch.py
```

The launch defaults are `baudrate:=57600` and `arduino_port:=/dev/ttyUSB0`. Override them when needed:

```bash
ros2 launch motor_control motor.launch.py baudrate:=57600 arduino_port:=/dev/ttyUSB9
```

The endpoint subscribes to `/nav_cmd` (`motor_control_interface/msg/VelAngle`) and also reads `/estimate_twist` and `/set_manual_control`. For keyboard control, run [teleop](../teleop/README.md) in another sourced terminal. Do not send motion commands unless the cart is secured in a suitable test area.

## Send a Command

For a stationary/zero command, publish the actual `VelAngle` schema (it has no header):

```bash
ros2 topic pub --once /nav_cmd motor_control_interface/msg/VelAngle "{vel: 0.0, angle: 0.0}"
```

The legacy `resource/startup_script.sh` configures a host udev rule and performs system-level package changes before building. Review that script before using it; it is separate from the Docker-based autonomous launcher.


