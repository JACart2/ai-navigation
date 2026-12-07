# Navigation Interfaces

This package defines ROS 2 messages used by navigation, localization, and obstacle-processing nodes.

## Messages

`LatLongPoint.msg`
```text
std_msgs/Header header
float64 latitude
float64 longitude
float64 elevation
```

`LatLongArray.msg`
```text
std_msgs/Header header
LatLongPoint[] gpspoints
```

`LocalPointsArray.msg`
```text
std_msgs/Header header
geometry_msgs/Pose[] localpoints
std_msgs/Float64 total_distance
```

`Stop.msg`
```text
std_msgs/Header header
bool stop
std_msgs/String sender_id
float64 distance
```

`VehicleState.msg`
```text
std_msgs/Header header
bool is_navigating
bool reached_destination
bool stopped
```

`WaypointsArray.msg`
```text
std_msgs/Header header
sensor_msgs/NavSatFix[] waypoints
```

`Obstacle.msg`
```text
std_msgs/Header header
geometry_msgs/PointStamped pos
float64 radius
bool followable
```

`ObstacleArray.msg`
```text
std_msgs/Header header
Obstacle[] obstacles
```