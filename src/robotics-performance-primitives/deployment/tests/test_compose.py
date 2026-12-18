# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import subprocess
from unittest.mock import patch

import pytest
import yaml

from deployment.operate.preflight import SERVICE_OWNERS
from deployment.render.camera_config import ConfigurationError, load_mapping
from deployment.render.compose import GUI_SERVICES, SERVICES, SHM_CONSUMERS, main, render


@pytest.fixture
def site(tmp_path):
    config = load_mapping(Path(__file__).parents[1] / "config/site.example.yaml")
    path = tmp_path / "site.yaml"
    path.write_text(yaml.safe_dump(config))
    return path, config


def test_full_stack_excludes_opt_in_services_and_gripper_client(site, tmp_path):
    path, _ = site
    compose, runtime = render(path, tmp_path / "bundle", ["full"])
    assert set(compose["services"]) == set(SERVICES) - {"robot-viewer", "pi05-policy"}
    assert "gripper-client" not in compose["services"]
    assert runtime["environment"]["ROS_DOMAIN_ID"] == "131"
    for service in compose["services"].values():
        assert service["user"] == "1000:1000"
        assert service["read_only"]
        assert service["restart"] == "no"
        assert "privileged" not in service and "ipc" not in service
        assert not service.get("environment")
        assert "env_file" not in service
        assert service["network_mode"] == "host"


def test_vla_profile_renders_isolated_model_and_ordered_dependencies(site, tmp_path):
    from deployment.operate.bringup import startup_stages

    path, config = site
    config["paths"]["pi05_model"] = "models/pi05"
    config["images"]["pi05"] = "rpp-pi05:0.1.0"
    config["services"]["pi05-policy"] = {"cpuset": "4-5", "accelerators": ["gpu"]}
    path.write_text(yaml.safe_dump(config))
    compose, runtime = render(path, tmp_path / "bundle", ["vla"])
    service = compose["services"]["pi05-policy"]
    mounts = {mount["target"]: mount for mount in service["volumes"]}
    assert mounts["/models/pi05"]["source"] == str(tmp_path / "models/pi05")
    assert mounts["/models/pi05"]["read_only"]
    assert not mounts["/var/cache/rpp"]["read_only"]
    assert not mounts["/var/lib/rpp"]["read_only"]
    assert service["devices"] == ["/dev/dri/renderD128:/dev/dri/renderD128:rw"]
    assert service["group_add"] == ["992"]
    assert runtime["services"]["pi05-policy"]["argv"] == [
        "/usr/local/bin/pi05-entrypoint", "--deployment-config",
        "/etc/rpp/config/pi05_deployment.yaml"]
    assert {"policy-cameras", "constraint-control"} <= service["depends_on"].keys()
    assert "fr3-controllers" in compose["services"]
    order = [name for _, names in startup_stages(compose) for name in names]
    assert order.index("policy-cameras") < order.index("pi05-policy")
    assert order.index("constraint-control") < order.index("pi05-policy")
    assert order.index("action-executor") < order.index("pi05-policy")
    compose_path = tmp_path / "vla-compose.yaml"
    compose_path.write_text(yaml.safe_dump(compose))
    result = subprocess.run(
        ["docker", "compose", "-f", str(compose_path), "config", "--quiet"],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize("missing", ["pi05_model", "pi05"])
def test_vla_requires_its_model_and_image(site, tmp_path, missing):
    path, config = site
    config["paths"]["pi05_model"] = "models/pi05"
    config["images"]["pi05"] = "rpp-pi05:0.1.0"
    del config["paths" if missing == "pi05_model" else "images"][missing]
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ConfigurationError):
        render(path, tmp_path / "bundle", ["vla"])


def test_vla_profile_supports_simulated_sites(site, tmp_path):
    path, config = site
    config["hardware"] = "simulated"
    config["paths"]["pi05_model"] = "models/pi05"
    config["images"]["simulation"] = "rpp-simulation:0.1.0"
    config["images"]["pi05"] = "rpp-pi05:0.1.0"
    config["services"]["pi05-policy"] = {"cpuset": "4-5", "accelerators": ["gpu"]}
    path.write_text(yaml.safe_dump(config))
    compose, runtime = render(path, tmp_path / "bundle", ["simulation", "vla"])
    assert {"pi05-policy", "sim-scene", "env-colliders", "policy-cameras", "operator-ui"} <= set(compose["services"])
    assert "fr3-controllers" not in compose["services"]
    assert runtime["services"]["pi05-policy"]["argv"] == [
        "/usr/local/bin/pi05-entrypoint", "--deployment-config",
        "/etc/rpp/config/pi05_deployment.yaml",
        "--ros-args", "-p", "use_sim_time:=true",
    ]
    compose_path = tmp_path / "sim-vla-compose.yaml"
    compose_path.write_text(yaml.safe_dump(compose))
    result = subprocess.run(
        ["docker", "compose", "-f", str(compose_path), "config", "--quiet"],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr


def test_previous_skipped_gpu_config_remains_supported(site, tmp_path):
    path, config = site
    config["qualification"]["gpu"] = "skipped"
    path.write_text(yaml.safe_dump(config))
    compose, _ = render(path, tmp_path / "bundle", ["full"])
    assert compose["services"]["policy-cameras"]["image"] == "rpp-capture:0.1.0"


def test_shared_socket_mount_uses_identical_paths_and_no_shared_host_ipc(site, tmp_path):
    compose, _ = render(site[0], tmp_path / "bundle", ["full"])
    sources = set()
    for name in SHM_CONSUMERS:
        mount = next(m for m in compose["services"][name]["volumes"]
                     if m["target"] == "/run/rpp/camera_shm")
        sources.add(mount["source"])
    assert len(sources) == 1


def test_gpu_rviz_uses_explicit_render_device_without_forcing_software(site, tmp_path):
    path, config = site
    for name in ("operator-ui", "robot-viewer"):
        config["services"].setdefault(name, {})
        config["services"][name]["devices"] = ["/dev/dri/renderD128"]
        config["services"][name]["groups"] = [992]
    path.write_text(yaml.safe_dump(config))
    compose, runtime = render(path, tmp_path / "bundle", ["full", "robot-viewer"])
    for name in ("operator-ui", "robot-viewer"):
        assert compose["services"][name]["devices"] == [
            "/dev/dri/renderD128:/dev/dri/renderD128:rw",
        ]
        assert compose["services"][name]["group_add"] == ["992"]
        assert "LIBGL_ALWAYS_SOFTWARE" not in runtime["services"][name]["environment"]
        assert runtime["services"][name]["environment"]["HOME"] == "/tmp"


def test_robot_viewer_is_opt_in_and_nothing_depends_on_it(site, tmp_path):
    path, _ = site
    default, _ = render(path, tmp_path / "default", ["full"])
    assert "robot-viewer" not in default["services"]
    opted, _ = render(path, tmp_path / "opted", ["full", "robot-viewer"])
    assert opted["services"]["robot-viewer"].get("depends_on", {}) == {}
    assert all("robot-viewer" not in service.get("depends_on", {}) for service in opted["services"].values())


def test_inactive_controller_setup_uses_site_launch_names(site, tmp_path):
    path, config = site
    config["services"]["robot-hardware"]["launch_arguments"].update(
        robot_ns="other_arm", arm_controller="other_velocity",
    )
    path.write_text(yaml.safe_dump(config))
    compose, _ = render(path, tmp_path / "bundle", ["full"])
    assert compose["services"]["robot-hardware"]["x-rpp-inactive-controller"] == {
        "name": "other_velocity", "manager": "/other_arm/controller_manager",
    }


def test_gui_and_rt_privileges_are_scoped(site, tmp_path):
    compose, runtime = render(site[0], tmp_path / "bundle", ["full"])
    for name, service in compose["services"].items():
        assert ("cap_add" in service) == (name in {"robot-hardware", "constraint-control"})
        assert ("environment" in runtime["services"][name]) == (name in GUI_SERVICES)
    assert compose["services"]["constraint-control"]["cpuset"] == "4-11,15"


def test_full_compose_encodes_image_family_order(site, tmp_path):
    compose, _ = render(site[0], tmp_path / "bundle", ["full"])
    services = compose["services"]
    assert "camera-capture" in services["robot-hardware"]["depends_on"]
    assert "policy-cameras" in services["online-calibration"]["depends_on"]
    for name in ("operator-ui",):
        assert {"semantic-perception", "scene-geometry"} <= services[name]["depends_on"].keys()
    assert {"operator-ui"} <= services["constraint-control"]["depends_on"].keys()


def test_launch_values_are_passed_without_a_shell(site, tmp_path):
    path, config = site
    config["services"]["semantic-perception"]["launch_arguments"]["device"] = "CPU"
    path.write_text(yaml.safe_dump(config))
    _, runtime = render(path, tmp_path / "bundle", ["full"])
    assert "device:=CPU" in runtime["services"]["semantic-perception"]["argv"]
    assert "start_control_controllers:=false" in runtime["services"]["robot-hardware"]["argv"]


@pytest.mark.parametrize("change", [
    lambda c: c.update(unknown=True),
    lambda c: c["user"].update(uid=0),
    lambda c: c["ros"].update(domain_id=True),
    lambda c: c["services"].update(unknown={}),
    lambda c: c["services"]["robot-hardware"]["launch_arguments"].update(start_control_controllers=True),
    lambda c: c["services"]["camera-capture"].update(groups=["render"]),
    lambda c: c["services"]["camera-capture"].update(devices=["/dev:/dev"]),
    lambda c: c["services"]["camera-capture"].update(devices=["/dev/../etc"]),
    lambda c: c["qualification"].update(gpu="passed"),
    lambda c: c["gui"].update(display=False),
    lambda c: c["paths"].update(state="${HOME}/state"),
])
def test_invalid_site_fails_explicitly(site, tmp_path, change):
    path, config = site
    change(config)
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ConfigurationError):
        render(path, tmp_path / "bundle", ["full"])


def test_render_does_not_execute_docker_or_modify_existing_bundle(site, tmp_path):
    output = tmp_path / "output"
    with patch("subprocess.run") as run:
        assert main(["--config", str(site[0]), "--output", str(output)]) == 0
        assert main(["--config", str(site[0]), "--output", str(output)]) == 2
    run.assert_not_called()


def test_rendered_document_is_valid_compose(site, tmp_path):
    output = tmp_path / "compose"
    assert main(["--config", str(site[0]), "--output", str(output)]) == 0
    result = subprocess.run(
        ["docker", "compose", "-f", str(output / "compose.yaml"), "config", "--quiet"],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr


@pytest.fixture
def simulated_site(site):
    path, config = site
    config["hardware"] = "simulated"
    config["images"]["simulation"] = "rpp-simulation:0.1.0"
    config["accelerators"] = {"gpu": {"device": "/dev/dri/renderD128", "group": 992, "required": True}}
    config["services"]["sim-scene"] = {
        "accelerators": ["gpu"],
        "launch_arguments": {"scene": "pick_and_sort_scene.yaml"},
    }
    path.write_text(yaml.safe_dump(config))
    return path, config


@pytest.mark.parametrize("flag", ["show_gui", "debug_gui"])
def test_sim_scene_windows_get_the_display_and_keep_the_gpu(simulated_site, tmp_path, flag):
    path, config = simulated_site
    config["services"]["sim-scene"]["launch_arguments"][flag] = True
    path.write_text(yaml.safe_dump(config))
    compose, runtime = render(path, tmp_path / "bundle", ["full"])
    environment = runtime["services"]["sim-scene"]["environment"]
    assert environment["XAUTHORITY"] == "/run/rpp/xauthority" and environment["DISPLAY"]
    assert "NVIDIA_DRIVER_CAPABILITIES" not in environment
    assert "/dev/dri/renderD128:/dev/dri/renderD128:rw" in compose["services"]["sim-scene"]["devices"]
    assert "992" in compose["services"]["sim-scene"]["group_add"]
    targets = {volume["target"] for volume in compose["services"]["sim-scene"]["volumes"]}
    assert {"/run/rpp/xauthority", "/tmp/.X11-unix"} <= targets


def test_headless_sim_scene_gets_no_display(simulated_site, tmp_path):
    _, runtime = render(simulated_site[0], tmp_path / "bundle", ["full"])
    assert "DISPLAY" not in runtime["services"]["sim-scene"].get("environment", {})


def test_simulated_scene_replaces_capture_and_feeds_robot_hardware(simulated_site, tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.compose._is_nvidia_drm_device", lambda _: False)
    compose, runtime = render(simulated_site[0], tmp_path / "bundle", ["full"])
    services = compose["services"]
    assert "camera-capture" not in services
    assert {"sim-scene", "robot-hardware", "policy-cameras", "online-calibration"} <= set(services)
    assert compose["x-rpp-hardware"] == "simulated"
    assert services["sim-scene"]["image"] == "rpp-simulation:0.1.0"
    assert "depends_on" not in services["sim-scene"]
    assert runtime["services"]["sim-scene"]["argv"][:4] == [
        "ros2", "launch", "panda_umi_description", "sim_scene.launch.py"]
    assert "deploy" not in services["sim-scene"]
    assert "NVIDIA_VISIBLE_DEVICES" not in runtime["services"]["sim-scene"].get("environment", {})
    assert "/dev/dri/renderD128:/dev/dri/renderD128:rw" in services["sim-scene"]["devices"]
    assert "992" in services["sim-scene"]["group_add"]
    assert any(mount["target"] == "/run/rpp/camera_shm" for mount in services["sim-scene"]["volumes"])
    # Simulated robot-hardware runs ros2_control with TopicBasedHardwareInterface on rpp-simulation.
    assert services["robot-hardware"]["image"] == "rpp-simulation:0.1.0"
    assert services["robot-hardware"]["read_only"] is True
    assert runtime["services"]["env-colliders"]["argv"][:4] == [
        "ros2", "run", "generic_robot_description", "env_to_colliders_node.py"]
    assert services["env-colliders"]["image"] == "rpp-simulation:0.1.0"
    assert "env_or_cell_config:=panda_umi_description/config/pick_and_sort_scene.yaml" in (
        runtime["services"]["env-colliders"]["argv"]
    )
    assert services["robot-hardware"]["depends_on"] == {
        "sim-scene": {"condition": "service_started"}}
    assert "x-rpp-inactive-controller" not in services["robot-hardware"]
    assert runtime["services"]["robot-hardware"]["argv"][:4] == [
        "ros2", "launch", "panda_umi_description", "sim_control.launch.py"]
    assert "use_sim_time:=true" in runtime["services"]["robot-hardware"]["argv"]
    for name in ("scene-geometry", "semantic-perception"):
        assert "online-calibration" in services[name]["depends_on"]
    for name in ("constraint-control", "action-executor", "policy-cameras", "online-calibration"):
        assert "robot-hardware" in services[name]["depends_on"]
        assert "camera-capture" not in services[name]["depends_on"]
    for name in ("policy-cameras", "online-calibration"):
        assert "sim-scene" in services[name]["depends_on"]


def test_nvidia_drm_device_attaches_runtime_reservation_silently(simulated_site, tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.compose._is_nvidia_drm_device", lambda dev: dev == "/dev/dri/renderD128")
    monkeypatch.setattr("deployment.render.compose._nvidia_gpu_uuid", lambda dev: "GPU-test-uuid-128")
    compose, runtime = render(simulated_site[0], tmp_path / "bundle", ["full"])
    sim_scene = compose["services"]["sim-scene"]
    assert sim_scene["deploy"] == {"resources": {"reservations": {"devices": [
        {"driver": "nvidia", "device_ids": ["GPU-test-uuid-128"], "capabilities": ["gpu"]}]}}}
    assert "NVIDIA_VISIBLE_DEVICES" not in runtime["services"]["sim-scene"].get("environment", {})


def test_nvidia_drm_device_fails_when_uuid_unavailable(simulated_site, tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.compose._is_nvidia_drm_device", lambda dev: dev == "/dev/dri/renderD128")
    monkeypatch.setattr("deployment.render.compose._nvidia_gpu_uuid", lambda dev: None)
    with pytest.raises(ConfigurationError, match="could not resolve NVIDIA GPU UUID"):
        render(simulated_site[0], tmp_path / "bundle", ["full"])


def test_simulated_services_follow_the_simulator_clock(simulated_site, tmp_path):
    _, runtime = render(simulated_site[0], tmp_path / "bundle", ["full"])
    for name, service in runtime["services"].items():
        argv = service["argv"]
        if name == "sim-scene" or argv[0] != "ros2":
            continue
        assert "use_sim_time:=true" in argv, name
    assert runtime["services"]["manipulation"]["argv"][-3:] == ["--ros-args", "-p", "use_sim_time:=true"] \
        or runtime["services"]["manipulation"]["argv"][-2:] == ["-p", "use_sim_time:=true"]


def test_real_deployment_is_unchanged_and_never_gets_sim_time(site, tmp_path):
    _, runtime = render(site[0], tmp_path / "bundle", ["full"])
    assert "sim-scene" not in runtime["services"]
    assert not any("use_sim_time:=true" in service["argv"] for service in runtime["services"].values())


def test_simulated_policy_cameras_use_the_simulated_in_hand_camera(simulated_site, tmp_path):
    _, runtime = render(simulated_site[0], tmp_path / "bundle", ["full"])
    argv = runtime["services"]["policy-cameras"]["argv"]
    assert "use_wrist_shm:=false" in argv and "use_sim_time:=true" in argv


def test_real_policy_cameras_read_wrist_from_shm(site, tmp_path):
    _, runtime = render(site[0], tmp_path / "bundle", ["full"])
    assert not any(
        arg.startswith(("use_wrist_shm", "start_realsense"))
        for arg in runtime["services"]["policy-cameras"]["argv"]
    )


def test_simulated_hardware_value_is_validated(site, tmp_path):
    path, config = site
    config["hardware"] = "virtual"
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ConfigurationError, match="hardware must be real or simulated"):
        render(path, tmp_path / "bundle", ["full"])


def test_nvidia_gpu_setting_is_rejected(simulated_site, tmp_path):
    path, config = simulated_site
    config["services"]["sim-scene"]["nvidia_gpu"] = True
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ConfigurationError, match="missing or unknown fields"):
        render(path, tmp_path / "bundle", ["full"])


def test_simulation_profile_renders_the_demo_and_needs_simulated_hardware(site, tmp_path):
    path, config = site
    with pytest.raises(ConfigurationError, match="requires hardware: simulated"):
        render(path, tmp_path / "real", ["simulation"])
    example = load_mapping(Path(__file__).parents[1] / "config/site.sim-manipulation.example.yaml")
    path.write_text(yaml.safe_dump(example))
    compose, runtime = render(path, tmp_path / "sim", ["simulation"])
    assert set(compose["services"]) == {
        "sim-scene", "robot-hardware", "env-colliders", "scene-geometry",
        "semantic-perception", "constraint-control", "action-executor", "mode-manager",
        "manipulation", "policy-cameras", "operator-ui", "online-calibration",
    }
    assert "--ros-args" in runtime["services"]["env-colliders"]["argv"]
    assert "is_simulation:=true" in runtime["services"]["constraint-control"]["argv"]
    assert "show_gui:=false" in runtime["services"]["sim-scene"]["argv"]
    assert runtime["services"]["robot-hardware"]["argv"][:4] == [
        "ros2", "launch", "panda_umi_description", "sim_control.launch.py"]
    assert compose["services"]["robot-hardware"]["depends_on"] == {
        "sim-scene": {"condition": "service_started"}}
    assert "depends_on" not in compose["services"]["env-colliders"]


def test_simulated_full_profile_includes_the_collider_feed(simulated_site, tmp_path):
    compose, _ = render(simulated_site[0], tmp_path / "bundle", ["full"])
    assert "env-colliders" in compose["services"]
    assert compose["services"]["env-colliders"]["image"] == "rpp-simulation:0.1.0"


def test_real_manipulation_profile_includes_simulator_free_collider_feed(site, tmp_path):
    compose, runtime = render(site[0], tmp_path / "bundle", ["manipulation"])
    assert "env-colliders" in compose["services"]
    assert compose["services"]["env-colliders"]["image"] == "rpp-control:0.1.0"
    assert "start_env_colliders:=false" in runtime["services"]["constraint-control"]["argv"]



def test_sim_manipulation_profile_renders_the_classic_demo(tmp_path):
    example = load_mapping(Path(__file__).parents[1] / "config/site.sim-manipulation.example.yaml")
    path = tmp_path / "sim.yaml"
    path.write_text(yaml.safe_dump(example))
    compose, _ = render(path, tmp_path / "bundle", ["sim-manipulation"])
    services = set(compose["services"])
    assert {"sim-scene", "robot-hardware", "semantic-perception", "constraint-control",
            "manipulation"} <= services
    assert "policy-cameras" not in services
    real = load_mapping(Path(__file__).parents[1] / "config/site.example.yaml")
    real_path = tmp_path / "real.yaml"
    real_path.write_text(yaml.safe_dump(real))
    with pytest.raises(ConfigurationError, match="requires hardware: simulated"):
        render(real_path, tmp_path / "real-bundle", ["sim-manipulation"])


def test_camera_capture_runs_the_installed_public_entrypoint():
    command = SERVICES["camera-capture"][2]
    assert command[:4] == ["ros2", "run", "rpp_camera_capture", "camera_capture_node"]
    assert "/etc/rpp/cameras/camera-capture.yaml" in command
    assert "camera_capture_node" in SERVICE_OWNERS["camera-capture"]


def test_camera_capture_entrypoint_is_installed_by_the_pinned_package():
    cmake = Path(__file__).parents[2] / "rpp/perception/rpp-camera-capture/CMakeLists.txt"
    text = cmake.read_text()
    assert "add_executable(camera_capture_node" in text
    assert "project(rpp_camera_capture" in text


def test_render_refuses_an_existing_output_directory_with_a_clear_message(site, tmp_path, capsys):
    path, _ = site
    output = tmp_path / "rendered"
    output.mkdir()
    assert main(["--config", str(path), "--output", str(output)]) == 2
    assert "already exists" in capsys.readouterr().err


def test_site_accelerators_are_emitted_for_preflight(site, tmp_path):
    path, config = site
    compose, _ = render(path, tmp_path / "bundle", ["full"])
    assert compose["x-rpp-accelerators"] == {
        "gpu": {"device": "/dev/dri/renderD128", "group": 992, "required": True},
        "npu": {"device": "/dev/accel/accel0", "group": 992, "required": False},
    }


@pytest.mark.parametrize("accelerators", [
    {"gpu": {"device": "dri/renderD128", "group": 992}},
    {"gpu": {"device": "/dev/dri/renderD128", "group": "992"}},
    {"gpu": {"device": "/dev/dri/renderD128", "group": 992, "required": "yes"}},
    {"tpu": {"device": "/dev/accel/accel1", "group": 992}},
])
def test_invalid_accelerator_declarations_are_rejected(site, tmp_path, accelerators):
    path, config = site
    config["accelerators"] = accelerators
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ConfigurationError):
        render(path, tmp_path / "bundle", ["full"])


def test_service_accelerator_reference_adds_its_device_and_group(site, tmp_path):
    path, config = site
    config["services"]["semantic-perception"] = {"accelerators": ["gpu"], "groups": [44]}
    path.write_text(yaml.safe_dump(config))
    compose, _ = render(path, tmp_path / "bundle", ["full"])
    service = compose["services"]["semantic-perception"]
    assert "/dev/dri/renderD128:/dev/dri/renderD128:rw" in service["devices"]
    assert service["group_add"] == ["44", "992"]


@pytest.mark.parametrize("change", [
    lambda c: c["services"]["semantic-perception"].update(accelerators=["tpu"]),
    lambda c: c["services"]["semantic-perception"].update(accelerators="gpu"),
    lambda c: (c.pop("accelerators"), c["services"]["semantic-perception"].update(accelerators=["gpu"])),
])
def test_unknown_or_undeclared_accelerator_reference_is_rejected(site, tmp_path, change):
    path, config = site
    change(config)
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ConfigurationError):
        render(path, tmp_path / "bundle", ["full"])
