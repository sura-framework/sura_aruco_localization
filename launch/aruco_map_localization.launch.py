import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


NODE_NAME = "aruco_map_localization"


def load_yaml(path):
    try:
        with open(path, "r", encoding="utf-8") as file:
            data = yaml.safe_load(file) or {}
    except FileNotFoundError:
        raise RuntimeError(f"File not found: {path}") from None
    except yaml.YAMLError as error:
        raise RuntimeError(f"{path} is not a valid YAML file: {error}") from None
    if not isinstance(data, dict):
        raise RuntimeError(f"{path} must contain 'key: value' pairs.")
    return data


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def number_list(value, sizes, name, path):
    if not isinstance(value, list) or len(value) not in sizes or not all(map(number, value)):
        expected = " or ".join(str(size) for size in sizes)
        raise RuntimeError(f"{path}: {name} must be a list of {expected} numbers, got {value}.")
    return [float(item) for item in value]


def map_parameters(path):
    """Read a marker map and return the parameters of the node."""
    data = load_yaml(path)

    markers = data.get("markers")
    if not isinstance(markers, dict) or not markers:
        raise RuntimeError(f"{path}: 'markers' must contain at least one marker.")

    marker_frame = str(data.get("marker_frame") or "").strip("/")
    if not marker_frame:
        raise RuntimeError(f"{path}: 'marker_frame' is missing.")

    marker_size = data.get("marker_size", 0.30)
    if not number(marker_size) or marker_size <= 0:
        raise RuntimeError(f"{path}: 'marker_size' must be a positive number.")

    parameters = {"marker_frame": marker_frame, "marker_size": float(marker_size)}

    for marker_id, pose in markers.items():
        if not str(marker_id).isdigit():
            raise RuntimeError(f"{path}: '{marker_id}' is not a valid marker id.")
        parameters[f"aruco_map.{marker_id}"] = number_list(
            pose, (3, 4), f"marker {marker_id}", path
        )

    mesh = data.get("mesh") or {}
    if mesh.get("path"):
        parameters["mesh_path"] = str(mesh["path"])
        parameters["mesh_scale"] = number_list(
            mesh.get("scale", [1.0, 1.0, 1.0]), (3,), "mesh.scale", path
        )
        parameters["mesh_pos"] = number_list(
            mesh.get("position", [0.0, 0.0, 0.0]), (3,), "mesh.position", path
        )
        parameters["mesh_yaw"] = float(mesh.get("yaw", 0.0))

    return parameters


def launch_setup(context, *args, **kwargs):
    def argument(name):
        return LaunchConfiguration(name).perform(context).strip()

    robot_namespace = argument("robot_namespace").strip("/")
    if not robot_namespace:
        raise RuntimeError("Launch argument 'robot_namespace' cannot be empty.")

    config_dir = os.path.join(get_package_share_directory("sura_aruco_localization"), "config")
    params_file = argument("params_file") or os.path.join(config_dir, "aruco_localization.yaml")
    map_file = argument("map_file") or os.path.join(config_dir, "maps", "cirtesu.yaml")

    parameters = load_yaml(params_file).get(NODE_NAME, {}).get("ros__parameters", {})
    parameters.update(map_parameters(os.path.expanduser(map_file)))

    for name in ("base_frame", "camera_frame", "aruco_topic"):
        if argument(name):
            parameters[name] = argument(name)

    return [
        Node(
            package="sura_aruco_localization",
            executable="aruco_map_localization_node",
            name=NODE_NAME,
            namespace=f"/{robot_namespace}",
            output="screen",
            parameters=[parameters],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace", default_value="bluerov"),
            DeclareLaunchArgument(
                "map_file",
                default_value="",
                description="Marker map. By default, the CIRTESU tank.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value="",
                description="Parameters of the node. By default, config/aruco_localization.yaml.",
            ),
            DeclareLaunchArgument(
                "base_frame", default_value="", description="Replaces base_frame of params_file."
            ),
            DeclareLaunchArgument(
                "camera_frame", default_value="", description="Replaces camera_frame of params_file."
            ),
            DeclareLaunchArgument(
                "aruco_topic", default_value="", description="Replaces aruco_topic of params_file."
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
