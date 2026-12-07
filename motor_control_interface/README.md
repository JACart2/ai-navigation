# Motor Control Interface

This package defines the command message published to `/nav_cmd` and consumed by `motor_endpoint` and `teleop_node`.

## `VelAngle.msg`

```text
float64 vel
float64 angle
```

The message has no header. The interpretation and unit conversion of these values depends on the publisher and motor endpoint configuration; see [motor control](../motor_control/README.md) and [teleop](../teleop/README.md).

