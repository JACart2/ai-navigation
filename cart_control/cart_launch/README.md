# Cart Launch

This package provides per-cart configuration and the top-level autonomy launch. `autonomous_launcher.launch.py` selects a cart (`james` or `madison`) and includes the MOLA autonomy launch. The stack can start Velodyne LiDAR, optional ZED cameras, MOLA map localization, navigation, RViz, rosbridge, and motor control, depending on launch settings and available dependencies.

## Recommended Host Entry Point

From the repository root, use the Docker-aware helper described in the [root README](../../README.md#autonomous-stack):

```bash
scripts/launch_mola_stack.sh --cart james --no-motor
```

The helper uses Docker Compose by default on the host. Motor control is enabled by default unless disabled with `--no-motor` or `enable_motor:=false`; only enable it when the cart is ready for motion.

## Docker Development Environment

The [`docker_files`](../../../docker_files/README.md) directory is a separate repository alongside `ai-navigation`. It contains the Compose configuration and development scripts. For an interactive backend environment, run `dev-run-backend.sh` from the root of the `docker_files` checkout (the script calls other files relative to that directory):

```bash
cd ~/docker_files
./dev-run-backend.sh
```

The script configures the cart and ROS domain (defaults to James and domain `0`), starts dashboard registration, runs the host network/display setup, then builds and recreates the frontend and backend containers. The frontend runs at [http://localhost:5173](http://localhost:5173). The backend is intentionally kept idle with `tail -f /dev/null`, so this does not launch the cart stack automatically. It opens VS Code attached to the backend when the `code` command is available, then attaches a terminal in `/root/dev_ws` with ROS 2 Jazzy and the workspace overlays sourced. From that terminal, start the stack manually:

```bash
ros2 launch cart_launch autonomous_launcher.launch.py cart:=james
```

Compose mounts the host workspace at `$HOME/dev_ws` into `/root/dev_ws` in the container; build and source that workspace there before launching. The script accepts optional cart name and ROS domain positional arguments, for example `./dev-run-backend.sh madison 1`.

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


