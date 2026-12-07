# Cart Launch

This package provides per-cart configuration and the top-level autonomy launch. `autonomous_launcher.launch.py` selects a cart (`james` or `madison`) and includes the MOLA autonomy launch. The stack can start Velodyne LiDAR, optional ZED cameras, MOLA map localization, navigation, RViz, rosbridge, and motor control, depending on launch settings and available dependencies.

## Recommended Host Entry Point

From the repository root, use the Docker-aware helper described in the [root README](../../README.md#autonomous-stack):

```bash
scripts/launch_mola_stack.sh --cart james --no-motor
```

The helper uses Docker Compose by default on the host. Motor control is enabled by default unless disabled with `--no-motor` or `enable_motor:=false`; only enable it when the cart is ready for motion.

## Direct ROS Launch
                
Inside an environment where this workspace and all runtime dependencies are already built and sourced, launch the package directly:

```bash
ros2 launch cart_launch autonomous_launcher.launch.py cart:=james
```

The launcher supports `cart:=james|madison`, a per-cart `cart_config_path`, and options such as `start_cameras`, `enable_aad`, and `launch_aad_node`. Inspect the launch arguments in the target ROS environment with:

```bash
ros2 launch cart_launch autonomous_launcher.launch.py --show-args
```

Sensor/localization settings and the optional auto-localization supervisor are documented in [localization_launch](../localization_launch/README.md).


