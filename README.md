# sura_aruco_localization

Gives the position and heading of a robot from ArUco markers placed at known positions.
It works with any map: you only write where your markers are.

It uses the detections of [aruco_opencv](https://github.com/fictionlab/ros_aruco_opencv) and
publishes the pose of the robot, ready for `robot_localization`.

## Use it with your own markers

### 1. Print the markers

Print markers of one dictionary, all with the same size, and write both values in the
configuration of the detector, `sura_cameras/config/<camera>/aruco_tracker.yaml`:

```yaml
marker_dict: 4X4_1000
marker_size: 0.3      # side of the black square, in metres
```

A wrong `marker_size` makes every distance wrong in the same proportion, so measure the printed
marker. The camera must be calibrated.

### 2. Write your map

Copy the template and write one line per marker:

```bash
cp config/maps/template.yaml ~/my_map.yaml
```

```yaml
marker_frame: world_ned
marker_size: 0.30

markers:
  # "id": [x, y, z, yaw]   metres and radians
  "0": [0.0, 0.0, 2.0, 0.0]
  "1": [1.0, 0.0, 2.0, 0.0]
```

With `marker_frame: world_ned`, x points north, y points east and **z points down**: a marker on
the floor, two metres below the origin, has `z: 2.0`. You can choose any origin and any "north".

`yaw` is the rotation of the marker around the vertical axis. If a marker is rotated and its
`yaw` is not, the heading of the robot will be wrong by that angle.

### 3. Say which frames your robot uses

The node needs the frame of the robot and the optical frame of the camera. The transform between
both must exist; it normally comes from the robot description. By default they are
`<robot_namespace>/base_link` and `<robot_namespace>/camera_down/optical_frame`. If yours are
different, pass them in the next step with `base_frame:=` and `camera_frame:=`.

### 4. Launch it

```bash
ros2 launch sura_aruco_localization aruco_map_localization.launch.py \
  robot_namespace:=my_robot \
  map_file:=$HOME/my_map.yaml
```

The camera and the detector are started separately, with `sura_cameras`.

### 5. Check it in RViz

Set `world_ned` as fixed frame and add a `MarkerArray` display with the topic
`/<robot_namespace>/aruco/markers`. The green boxes are the markers of your map, and the ones that
the camera sees turn yellow. Check that:

- the boxes are where the real markers are;
- the box that turns yellow is the one below the camera;
- moving the robot north increases x, and turning it clockwise increases the heading.

```bash
ros2 topic echo /my_robot/sensors/aruco/pose_enu
```

## Limitation

The markers must lie on a horizontal plane, such as the floor, because the map only stores their
rotation around the vertical axis. Markers on a wall are not supported.

## Maps included

| File | Description |
| --- | --- |
| `config/maps/cirtesu.yaml` | CIRTESU tank. It is the one used without `map_file`. |
| `config/maps/template.yaml` | Commented template for a new map. |
| `config/maps/test_two_markers.yaml` | Two markers one metre apart, for a first test. |

## Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `robot_namespace` | `bluerov` | Namespace of the node, the topics and the frames. |
| `map_file` | CIRTESU map | Path of the map. |
| `params_file` | `config/aruco_localization.yaml` | Parameters of the node: filter, covariance and topics. |
| `base_frame`, `camera_frame`, `aruco_topic` | from `params_file` | Replace that value. |

A frame or topic without `/` at the beginning belongs to the robot namespace. A map frame is used
as it is written.

## Topics

| Topic | Type | Description |
| --- | --- | --- |
| `down_camera/aruco_detections` | `aruco_opencv_msgs/ArucoDetection` | Input. |
| `sensors/aruco/pose_enu` | `geometry_msgs/PoseWithCovarianceStamped` | Pose of the robot in `world_ned`, with the time of the image. The name of the topic is kept for compatibility. |
| `aruco/markers` | `visualization_msgs/MarkerArray` | Map for RViz. Only published while someone is subscribed. |

## When something fails

| Message | What to do |
| --- | --- |
| `Marker N has been detected but it is not in the map` | Add it to the map, or check that `marker_dict` is right. |
| `No transform from '<robot>' to '<camera>'` | Check `base_frame` and `camera_frame`, and that the robot description is running. |
| `No transform from 'world_ned' to '<map frame>'` | Publish that transform, or use `marker_frame: world_ned`. |
| No message and no pose | Check that `ros2 topic hz /<robot_namespace>/down_camera/aruco_detections` shows detections. |

## Author

Salvador López-Barajas, CIRTESU, Universitat Jaume I
