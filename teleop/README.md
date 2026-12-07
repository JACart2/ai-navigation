# Teleop

The `teleop_node` publishes keyboard-generated `motor_control_interface/msg/VelAngle` commands to `/nav_cmd`. It requires the `motor_endpoint` to be running; see [motor control](../motor_control/README.md).

Run it in a sourced terminal with interactive keyboard input:

```bash
ros2 run teleop teleop_node
```

Keys: `w`/`x` increase/decrease the target velocity, `a`/`d` steer left/right, and `s` or Space sends a zero command. Press Ctrl-C to exit. Use the stop key before exiting and keep the cart in a controlled test area.
