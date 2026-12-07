# Navigation

This package contains graph-based global planning, local planning, graph/path visualization, obstacle conversion, and test utilities. Its interfaces are defined in [navigation_interface](../navigation_interface/README.md).

## Launch

After building and sourcing the workspace (see the [root README](../README.md#local-ros-build)), start the navigation nodes with:

```bash
ros2 launch navigation navigation.launch.py calibration_config_file:=with_gps2_route_calibration.yaml
```

This launch starts the global and local planners, graph/path visualization, speed node, obstacle conversion, and point-cloud-to-laser-scan processing. The override selects a calibration file present in `navigation/maps`; the launch's default `SpeedBoiMap.yaml` is not included in this repository. Launch-file defaults use `/root/dev_ws/src/ai-navigation/navigation/maps`, which matches the Docker backend workspace mount. For another workspace location, pass `graph_dir` and `calibration_config_dir` explicitly as well. The launch expects the corresponding pose, path request, sensor, and configuration topics to be available. The cart-level MOLA autonomy entry point is documented in [cart_launch](../cart_control/cart_launch/README.md); this navigation launch alone does not bring up the full sensor/localization stack or motor endpoint.

## Simulation

The simulation launch starts RViz, the global and local planners, a simulated motor endpoint, the global test node, and graph visualization. Its default calibration file, `with_gps2_route_calibration.yaml`, is included in `navigation/maps`:

```bash
ros2 launch navigation sim_nav.launch.py
```

The launch files use graph and calibration parameters; see `navigation/maps/` for the available graph and calibration files. Launch arguments can be inspected with `ros2 launch navigation navigation.launch.py --show-args` and `ros2 launch navigation sim_nav.launch.py --show-args`.
