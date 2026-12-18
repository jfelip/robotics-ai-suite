"""Launch the resized wrist D405 and exterior policy camera streams."""

from __future__ import annotations

import glob
import os
from pathlib import Path
import re

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEPLOYMENT_FIELDS = {
    "schema_version", "use_shm_compressor", "output_width",
    "output_height", "png_compression", "exterior_roles", "d405_parent_frame",
}

_WRIST_SPEC = (
    "wrist",
    "/d405/d405/color/image_raw",
    "/d405/d405/color/image_raw_c/compressed",
)

_EXTERIOR_SPECS = (
    ("back_yn", "republish_exterior2", "exterior2_raw_topic", "exterior2_compressed_topic"),
    ("back_yp", "republish_exterior4", "exterior4_raw_topic", "exterior4_compressed_topic"),
)


class _UniqueKeyLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in result:
                raise ValueError(f"Invalid or duplicate camera configuration key: {key!r}")
            result[key] = self.construct_object(value_node, deep=deep)
        return result


def _fail(path, message: str):
    raise ValueError(f"{path}: {message}")


def _check_deployment_fields(path: Path, config) -> None:
    if (
        not isinstance(config, dict) or DEPLOYMENT_FIELDS - config.keys()
        or config.keys() - DEPLOYMENT_FIELDS - {"use_wrist_shm"}
    ):
        _fail(path, f"camera deployment must contain exactly {sorted(DEPLOYMENT_FIELDS)}")
    if type(config["schema_version"]) is not int or config["schema_version"] != 1:
        _fail(path, "unsupported camera deployment schema")


def _check_deployment_settings(path: Path, config: dict) -> None:
    for field in ("output_width", "output_height"):
        if type(config[field]) is not int or config[field] <= 0:
            _fail(path, f"{field} must be a positive integer")
    if type(config["png_compression"]) is not int or not 0 <= config["png_compression"] <= 9:
        _fail(path, "png_compression must be an integer in [0, 9]")
    if type(config["use_shm_compressor"]) is not bool:
        _fail(path, "use_shm_compressor must be a boolean")
    if "use_wrist_shm" in config and type(config["use_wrist_shm"]) is not bool:
        _fail(path, "use_wrist_shm must be a boolean")


def _check_exterior_roles(path: Path, roles) -> None:
    if (
        not isinstance(roles, list)
        or not roles
        or any(
            not isinstance(role, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", role)
            for role in roles
        )
    ):
        _fail(path, "exterior_roles must contain valid camera roles")
    if len(set(roles)) != len(roles):
        _fail(path, "duplicate exterior camera roles")


def load_camera_deployment(path: Path) -> dict:
    """Load a versioned deployment file and reject unsupported settings."""
    with path.open(encoding="utf-8") as handle:
        config = yaml.load(handle, Loader=_UniqueKeyLoader)
    _check_deployment_fields(path, config)
    _check_deployment_settings(path, config)
    _check_exterior_roles(path, config["exterior_roles"])
    if not isinstance(config["d405_parent_frame"], str) or not config["d405_parent_frame"].strip():
        _fail(path, "d405_parent_frame must be a nonempty string")
    return config


def _is_true(context, argument: str) -> bool:
    return LaunchConfiguration(argument).perform(context).strip().lower() in {
        "1", "true", "yes", "on"
    }


def _raw_to_shm(raw_topic: str, kind: str) -> str:
    suffix = "/image_raw"
    prefix = raw_topic[:-len(suffix)] if raw_topic.endswith(suffix) else raw_topic
    return f"{prefix}/shm/{kind}"


def _oneapi_ld_library_env() -> dict[str, str]:
    matches = glob.glob("/opt/intel/oneapi/compiler/*/lib/libsvml.so")
    if not matches:
        return {}
    lib_dir = os.path.dirname(sorted(matches)[-1])
    existing = os.environ.get("LD_LIBRARY_PATH", "")
    return {"LD_LIBRARY_PATH": f"{lib_dir}:{existing}" if existing else lib_dir}


def _setting(context, deployment: dict, name: str):
    return deployment[name] if name in deployment else LaunchConfiguration(name).perform(context)


def _resize_parameters(context, deployment: dict, input_topic: str, output_topic: str) -> dict:
    return {
        "input_topic": input_topic,
        "output_topic": output_topic,
        "output_width": int(_setting(context, deployment, "output_width")),
        "output_height": int(_setting(context, deployment, "output_height")),
        "png_compression": int(_setting(context, deployment, "png_compression")),
    }


def _wrist_resizer_node(context, deployment: dict) -> Node:
    _, raw_topic, compressed_topic = _WRIST_SPEC
    return Node(
        package="rpp_camera_shm",
        executable="image_resize_compressor",
        name="d405_image_resizer",
        parameters=[_resize_parameters(context, deployment, raw_topic, compressed_topic)],
        output="screen",
    )


def _active_cameras(context, deployment: dict) -> list:
    """Return (camera name, raw topic, compressed topic) for each exterior stream."""
    if deployment:
        return [
            (role, f"/{role}/color/image_raw", f"/{role}/color/image_raw_c/compressed")
            for role in deployment["exterior_roles"]
        ]
    return [
        (
            camera_name,
            LaunchConfiguration(raw_arg).perform(context),
            LaunchConfiguration(compressed_arg).perform(context),
        )
        for camera_name, flag_arg, raw_arg, compressed_arg in _EXTERIOR_SPECS
        if _is_true(context, flag_arg)
    ]


def _shm_compressor_node(context, deployment: dict, active: list) -> Node:
    return Node(
        package="rpp_camera_shm",
        executable="shm_image_compressor",
        name="shm_image_compressor",
        parameters=[
            {
                "camera_names": [camera for camera, _, _ in active],
                "region_topics": [_raw_to_shm(raw, "region") for _, raw, _ in active],
                "frame_topics": [_raw_to_shm(raw, "frame") for _, raw, _ in active],
                "output_topics": [compressed for _, _, compressed in active],
                "output_width": int(_setting(context, deployment, "output_width")),
                "output_height": int(_setting(context, deployment, "output_height")),
                "png_compression": int(_setting(context, deployment, "png_compression")),
            }
        ],
        additional_env=_oneapi_ld_library_env(),
        output="screen",
    )


def _republish_nodes(context, deployment: dict, active: list) -> list:
    if deployment:
        return [
            Node(
                package="rpp_camera_shm",
                executable="image_resize_compressor",
                name=f"{camera_name}_compressor",
                parameters=[_resize_parameters(context, deployment, raw_topic, compressed_topic)],
                output="screen",
            )
            for camera_name, raw_topic, compressed_topic in active
        ]
    return [
        Node(
            package="image_transport",
            executable="republish",
            name=f"{camera_name}_compressor",
            arguments=["raw", "compressed"],
            remappings=[
                ("in", raw_topic),
                ("out/compressed", compressed_topic),
            ],
            output="screen",
        )
        for camera_name, raw_topic, compressed_topic in active
    ]


def _tf_bridge(name: str, parent: str, child: str) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=["--frame-id", parent, "--child-frame-id", child],
        output="screen",
    )


def _spawn_cameras(context):
    deployment_path = LaunchConfiguration("deployment_config").perform(context)
    deployment = load_camera_deployment(Path(deployment_path)) if deployment_path else {}

    # rpp_camera_capture publishes the wrist D405 over SHM on real hardware; in simulation
    # sim_scene publishes /d405/d405/color/image_raw without SHM so use_wrist_shm is false.
    use_shm = deployment.get("use_shm_compressor", _is_true(context, "use_shm_compressor"))
    use_wrist_shm = (
        use_shm and deployment.get("use_wrist_shm", _is_true(context, "use_wrist_shm"))
    )

    nodes = []
    if not use_wrist_shm:
        nodes.append(_wrist_resizer_node(context, deployment))

    active = _active_cameras(context, deployment)
    shm_streams = [*active, _WRIST_SPEC] if use_wrist_shm else active
    if use_shm and shm_streams:
        nodes.append(_shm_compressor_node(context, deployment, shm_streams))
    else:
        nodes.extend(_republish_nodes(context, deployment, active))

    nodes.append(_tf_bridge(
        "d405_tf_bridge", _setting(context, deployment, "d405_parent_frame"), "d405_link",
    ))
    # Calibrated exterior TF is owned by online calibration in deployment mode.
    if not deployment:
        nodes.extend(
            _tf_bridge(
                f"{camera_name}_tf_bridge",
                LaunchConfiguration("exterior_parent_frame"),
                f"{camera_name}_color",
            )
            for camera_name, _, _ in active
        )
    return nodes


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            "deployment_config", default_value="",
            description=(
                "Versioned camera deployment YAML; authoritative over legacy launch tunables"
            ),
        ),
        DeclareLaunchArgument("use_shm_compressor", default_value="true"),
        DeclareLaunchArgument(
            "use_wrist_shm", default_value="true",
            description=(
                "Read wrist D405 frames from shared memory (rpp_camera_capture); set false "
                "when a simulator publishes only /d405/d405/color/image_raw"
            ),
        ),
        DeclareLaunchArgument("output_width", default_value="320"),
        DeclareLaunchArgument("output_height", default_value="180"),
        DeclareLaunchArgument("png_compression", default_value="3"),
        DeclareLaunchArgument("republish_exterior2", default_value="true"),
        DeclareLaunchArgument("republish_exterior4", default_value="true"),
        DeclareLaunchArgument("exterior2_raw_topic", default_value="/back_yn/color/image_raw"),
        DeclareLaunchArgument(
            "exterior2_compressed_topic",
            default_value="/back_yn/color/image_raw_c/compressed",
        ),
        DeclareLaunchArgument("exterior4_raw_topic", default_value="/back_yp/color/image_raw"),
        DeclareLaunchArgument(
            "exterior4_compressed_topic",
            default_value="/back_yp/color/image_raw_c/compressed",
        ),
        DeclareLaunchArgument("d405_parent_frame", default_value="panda_umi_d405_link"),
        DeclareLaunchArgument("exterior_parent_frame", default_value="world"),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_spawn_cameras)])
