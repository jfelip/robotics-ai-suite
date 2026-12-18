# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run a bounded, isolated Compose integration test; never attach real hardware."""

import argparse
import copy
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import uuid

import yaml

from deployment.render.camera_config import load_mapping
from deployment.render.compose import render


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, required=True, help="Directory produced by prepare_site")
    args = parser.parse_args(argv)
    deployment = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="rpp-compose-smoke-") as directory:
        root = Path(directory)
        shutil.copytree(args.site / "config", root / "config")
        shutil.copytree(args.site / "cameras", root / "cameras")
        controller_file = root / "config/nodes/controllers.yaml"
        controllers = load_mapping(controller_file)
        controllers["/**"]["controller_manager"]["ros__parameters"]["update_rate"] = 100
        controller_file.write_text(yaml.safe_dump(controllers))
        dds = root / "dds.xml"
        dds.write_text(
            '<CycloneDDS><Domain><General><Interfaces>'
            '<NetworkInterface name="eth0"/></Interfaces>'
            '<AllowMulticast>false</AllowMulticast></General><Discovery>'
            '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex>'
            '<Peers><Peer Address="robot-hardware"/><Peer Address="action-executor"/>'
            '<Peer Address="mode-manager"/><Peer Address="manipulation"/>'
            '<Peer Address="verifier"/></Peers></Discovery></Domain></CycloneDDS>'
        )
        config = load_mapping(deployment / "config/site.example.yaml")
        config["project"] = "rpp-smoke-" + uuid.uuid4().hex[:10]
        config["ros"].update(domain_id=219, dds_config=str(dds))
        config["paths"].update(config=str(root / "config"), cameras=str(root / "cameras"))
        config["services"]["robot-hardware"]["launch_arguments"].update({
            "use_fake_hardware": True, "start_gripper_node": False,
            "ros2_control_cpu_affinity": "4,5",
        })
        site_file = root / "site.yaml"
        site_file.write_text(yaml.safe_dump(config))
        bundle = root / "bundle"
        bundle.mkdir()
        compose, runtime = render(site_file, bundle, ["full"])
        selected = {"robot-hardware", "action-executor", "mode-manager", "manipulation"}
        compose["services"] = {
            name: service for name, service in compose["services"].items() if name in selected
        }
        for service in compose["services"].values():
            for key in ("network_mode", "devices", "cap_add", "ulimits", "depends_on"):
                service.pop(key, None)
            service["cpuset"] = "4,5"
            service["mem_limit"] = "2g"
        verifier = copy.deepcopy(compose["services"]["mode-manager"])
        verifier["command"] = ["verifier"]
        verifier["volumes"].append({
            "type": "bind", "source": str(deployment / "qualify/probes/compose_smoke_probe.py"),
            "target": "/tests/probe.py", "read_only": True,
        })
        verifier["depends_on"] = {name: {"condition": "service_started"} for name in selected}
        compose["services"]["verifier"] = verifier
        compose["networks"] = {"default": {"internal": True}}
        runtime["services"]["verifier"] = {"argv": ["timeout", "-k", "5", "45", "python3", "/tests/probe.py"]}
        (bundle / "runtime.json").write_text(json.dumps(runtime))
        compose_file = bundle / "compose.yaml"
        compose_file.write_text(yaml.safe_dump(compose))
        command = ["docker", "compose", "-f", str(compose_file)]
        try:
            result = subprocess.run(
                [*command, "up", "--no-build", "--abort-on-container-exit", "--exit-code-from", "verifier"],
                capture_output=True, text=True, timeout=75,
            )
            output = result.stdout + result.stderr
            print("\n".join(output.splitlines()[-45:]))
            if result.returncode or "PASS: cross-container DDS" not in output:
                diagnostic = subprocess.run(
                    [*command, "logs", "--no-color", "--tail", "60", "robot-hardware"],
                    capture_output=True, text=True, timeout=10,
                )
                print(diagnostic.stdout)
                return 1
            print("PASS: isolated Compose integration verified DDS, mounted parameters and disarmed state")
            return 0
        finally:
            subprocess.run([*command, "down", "--timeout", "5"], check=True, timeout=30)


if __name__ == "__main__":
    raise SystemExit(main())
