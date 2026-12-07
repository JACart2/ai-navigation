# ai-navigation

ROS 2 packages and launch tooling for JACart2.

## Packages

- [cart_launch](cart_control/cart_launch/README.md): cart-level autonomy launch files and per-cart configuration.
- [localization_launch](cart_control/localization_launch/README.md): LiDAR/MOLA localization, sensor bringup, and optional GPS-assisted recovery.
- [navigation](navigation/README.md): graph-based global/local planning, obstacle handling, and simulation tools.
- [navigation_interface](navigation_interface/README.md): messages used by navigation and localization nodes.
- [motor_control](motor_control/README.md): Arduino motor endpoint and its launch file.
- [motor_control_interface](motor_control_interface/README.md): motor command message.
- [teleop](teleop/README.md): keyboard control for a running motor endpoint.

## ROS 2 `resource/` Folders

ROS 2 Python package templates include a `resource/` directory with an empty marker file named after the package (for example, `teleop/resource/teleop`). The package's `setup.py` installs this marker into `share/ament_index/resource_index/packages`, allowing the ament index and ROS 2 tools to discover the installed package. Keep the marker and its filename; it is not a build artifact and is not recreated by each build. Other files in a `resource/` directory, such as `motor_control/resource/startup_script.sh`, are package-specific files rather than ROS 2-generated markers.

## Autonomous Stack

The repository's host-side autonomous launcher uses Docker Compose and runs ROS 2 Jazzy in the backend container. It expects a Compose project at `$HOME/docker_files/compose.yaml`, with a `backend` service, and a MOLA map at `maps/with_gps2.mm` in the workspace two levels above this repository. The workspace is mounted in the container at `/root/dev_ws`.

From the repository root, launch the James cart with motor control disabled:

```bash
scripts/launch_mola_stack.sh --cart james --no-motor
```

The helper defaults to the James cart and starts motor control unless `--no-motor` or `enable_motor:=false` is supplied. Only enable motor control when the cart and operating area are ready. Use `scripts/launch_mola_stack.sh --help` for supported options, including the Madison cart, optional UI, local ROS testing, and image building. The helper starts Docker Compose by default when run on the host.

To test localization recovery features, see [localization_launch](cart_control/localization_launch/README.md).

## Local ROS Build

For standalone package development, use a ROS 2 environment with the dependencies declared by the packages. Build from the workspace root (the directory containing `src/`):

```bash
cd /path/to/dev_ws
colcon build --symlink-install
source install/setup.bash
```

The autonomous Docker backend currently sources ROS 2 Jazzy. The legacy motor setup script at `motor_control/resource/startup_script.sh` performs host-level changes (including removing `brltty` and installing a udev rule), so review it before running it; it is not required by the Docker launcher.

## Manual Motor Control

With the workspace sourced and the cart connected, use separate terminals:

```bash
ros2 launch motor_control motor.launch.py
```

```bash
ros2 run teleop teleop_node
```

See [motor control](motor_control/README.md) and [teleop](teleop/README.md) for hardware setup and keyboard controls.

## Default Run Command

```bash
ros2 launch cart_launch autonomous_launcher.launch.py
```