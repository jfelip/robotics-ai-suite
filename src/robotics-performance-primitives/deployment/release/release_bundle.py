# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Freeze tested local image artifacts, software inventories and acceptance evidence."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import subprocess
import sys
import uuid

import yaml

from deployment.render.camera_config import load_mapping
from deployment.render.compose import PROFILES, SERVICES
from deployment.release.verify_bundle import sha256


GPU_WAIVED_GATES = [
    "representative semantic accuracy at production confidence",
    "sustained and concurrent GPU workload qualification",
    "thermal and long-run memory qualification",
    "real-time control timing impact",
]


def create_inventory(name, image):
    """Return an SPDX inventory; license approval is a separate human gate."""
    command = ["docker", "run", "--rm", "--network", "none", "--read-only",
               "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
               "--entrypoint", "dpkg-query", image,
               "-W", "-f=${Package}\\t${Version}\\t${Architecture}\\n"]
    result = subprocess.run(command, check=True, text=True, capture_output=True, timeout=40)
    packages = []
    for index, line in enumerate(result.stdout.splitlines()):
        package, version, architecture = line.split("\t")
        packages.append({
            "SPDXID": f"SPDXRef-Package-{index}", "name": package,
            "versionInfo": version, "downloadLocation": "NOASSERTION",
            "filesAnalyzed": False, "licenseConcluded": "NOASSERTION",
            "licenseDeclared": "NOASSERTION", "copyrightText": "NOASSERTION",
            "externalRefs": [{"referenceCategory": "PACKAGE-MANAGER",
                              "referenceType": "purl",
                              "referenceLocator": f"pkg:deb/ubuntu/{package}@{version}?arch={architecture}"}],
        })
    return {
        "spdxVersion": "SPDX-2.3", "dataLicense": "CC0-1.0", "SPDXID": "SPDXRef-DOCUMENT",
        "name": f"rpp-{name}-os-inventory",
        "documentNamespace": f"https://spdx.org/spdxdocs/rpp-{name}-{uuid.uuid4()}",
        "creationInfo": {"creators": ["Tool: rpp-release-bundle"],
                         "created": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")},
        "packages": packages,
        "relationships": [{"spdxElementId": "SPDXRef-DOCUMENT", "relationshipType": "DESCRIBES",
                           "relatedSpdxElement": package["SPDXID"]} for package in packages],
    }


def python_inventory(image: str, interpreter: str) -> list:
    """Read installed distribution metadata without importing inference or hardware code."""
    script = (
        "import importlib.metadata as m,json;"
        "print(json.dumps(sorted([{'name':d.metadata['Name'],'version':d.version}"
        " for d in m.distributions()],key=lambda d:d['name'].lower())))"
    )
    result = subprocess.run(
        ["docker", "run", "--rm", "--network", "none", "--read-only", "--cap-drop", "ALL",
         "--security-opt", "no-new-privileges", "--entrypoint", interpreter, image, "-c", script],
        check=True, text=True, capture_output=True, timeout=40,
    )
    return json.loads(result.stdout)


def validate_acceptance(path):
    evidence = json.loads(path.read_text())
    if evidence.get("passed") is not True or evidence.get("scope") != "offline-pre-cutover":
        raise ValueError("A passing offline pre-cutover acceptance report is required")
    required = {"deployment", "modes", "executor", "robot-launch", "calibration", "camera-capture",
                "queue", "geometry-mask", "compose", "camera", "calibration-mask"}
    if required - evidence.get("checks", {}).keys():
        raise ValueError("Incomplete acceptance evidence")
    for name in required:
        check = evidence["checks"][name]
        if "tests" in check:
            if check["tests"] <= 0 or check.get("errors", 0) or check.get("failures", 0):
                raise ValueError(f"Failed test suite: {name}")
        elif check.get("passed") is not True:
            raise ValueError(f"Failed acceptance check: {name}")
    return evidence


def validate_gpu_evidence(path, images):
    """Bind preliminary model checks to the exact released images, without upgrading their scope."""
    evidence = json.loads(path.read_text())
    if (not isinstance(evidence, dict) or evidence.get("passed") is not True
            or evidence.get("scope") != "bounded-model-only-gpu-tests"
            or evidence.get("production_qualified") is not False):
        raise ValueError("Expected passing bounded GPU model evidence, not a production qualification")
    image_records = evidence.get("images")
    checks = evidence.get("checks")
    if (not isinstance(image_records, dict) or not isinstance(checks, dict)
            or any(not isinstance(value, dict) or not isinstance(value.get("id"), str)
                   for value in image_records.values())):
        raise ValueError("GPU evidence lacks image/check records")
    checked_ids = {value["id"] for value in image_records.values()}
    if images["perception"]["id"] not in checked_ids:
        raise ValueError("GPU evidence image identities do not match the candidate")
    for check in ("gpu-device", "no-device", "semantic-cpu", "semantic-gpu"):
        result = checks.get(check)
        if not isinstance(result, dict) or result.get("passed") is not True:
            raise ValueError(f"Missing or failed GPU check: {check}")
    return evidence


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--acceptance", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--archive-images", action="store_true")
    parser.add_argument("--gpu-evidence", type=Path,
                        help="Optional passing model-only GPU report for these exact images")
    parser.add_argument("--accept-bounded-gpu-with-waivers", action="store_true",
                        help="Explicit owner acceptance of bounded evidence; remaining GPU gates waived")
    args = parser.parse_args(argv)
    output = args.output.resolve()
    try:
        if args.accept_bounded_gpu_with_waivers and not args.gpu_evidence:
            raise ValueError("GPU waiver acceptance requires --gpu-evidence for the exact candidate")
        evidence = validate_acceptance(args.acceptance)
        root = Path(__file__).resolve().parents[1]
        output.mkdir(exist_ok=False)
        manifest = {"schema_version": 1, "status": "pre-cutover-candidate",
                    "gpu_qualification": "skipped", "supervised_cutover": "not performed",
                    "license_approval": "required before distribution",
                    "build_reproducibility": "image artifacts frozen; upstream apt repositories not snapshotted",
                    "images": {}, "acceptance": evidence}
        (output / "inventories").mkdir()
        for family in sorted({SERVICES[name][0] for name in PROFILES["full"]}):
            tag = f"rpp-{family}:0.1.0"
            image = json.loads(subprocess.run(
                ["docker", "image", "inspect", tag], check=True, text=True, capture_output=True,
            ).stdout)[0]
            # Record the daemon's immutable image identity, not just its mutable tag.
            identifier = image["Config"]
            config_id = subprocess.run(
                ["docker", "image", "inspect", "--format", "{{.Id}}", tag],
                check=True, text=True, capture_output=True,
            ).stdout.strip()
            if evidence.get("images", {}).get(family) != config_id:
                raise ValueError(f"{family}: current image does not match acceptance evidence")
            manifest["images"][family] = {"tag": tag, "id": config_id,
                                          "labels": identifier.get("Labels", {}),
                                          "repository_digests": image.get("RepoDigests", [])}
            inventory = create_inventory(family, config_id)
            (output / "inventories" / f"{family}.spdx.json").write_text(json.dumps(inventory, indent=2) + "\n")
            python = {"system": python_inventory(config_id, "/usr/bin/python3")}
            if family == "perception":
                python["openvino"] = python_inventory(config_id, "/opt/openvino/bin/python")
            (output / "inventories" / f"{family}.python.json").write_text(json.dumps(python, indent=2) + "\n")
            print(f"Captured {family}: {config_id}", flush=True)
        if args.gpu_evidence:
            manifest["gpu_qualification"] = "model-only; production qualification pending"
            manifest["gpu_model_evidence"] = validate_gpu_evidence(args.gpu_evidence, manifest["images"])
            if args.accept_bounded_gpu_with_waivers:
                manifest["gpu_qualification"] = "completed-by-owner-acceptance-with-waivers"
                manifest["gpu_waived_gates"] = GPU_WAIVED_GATES
                manifest["gpu_acceptance_basis"] = "bounded model evidence; not measured full qualification"
        shutil.copyfile(root / "runtime.sources.yaml", output / "runtime.sources.yaml")
        (output / "README.md").write_text(
            (root / "README.md").read_text().replace(
                "../docs/deployment/", "tooling/docs/deployment/",
            ),
        )
        for name in ("pre-cutover.md", "real-hardware.md"):
            (output / name).write_text(
                (root.parent / "docs" / "deployment" / name).read_text().replace(
                    "(cli-and-runtime-reference.md",
                    "(tooling/docs/deployment/cli-and-runtime-reference.md",
                ),
            )
        shutil.copytree(root / "config", output / "config")
        shutil.copytree(root, output / "tooling/deployment",
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".pytest_cache"))
        shutil.copytree(root.parent / "docs", output / "tooling/docs")
        prepared_site = args.acceptance.parent / "site"
        for directory in ("config", "cameras"):
            if not (prepared_site / directory).is_dir():
                raise ValueError(f"Acceptance lacks prepared site template: {directory}")
            shutil.copytree(prepared_site / directory, output / "site-template" / directory)
        site = load_mapping(output / "config/site.example.yaml")
        site["qualification"]["gpu"] = (
            "accepted-with-waivers" if args.accept_bounded_gpu_with_waivers
            else "model-only" if args.gpu_evidence else "skipped"
        )
        site["images"] = {family: info["id"] for family, info in manifest["images"].items()}
        (output / "config/site.frozen.example.yaml").write_text(
            yaml.safe_dump(site, sort_keys=False)
        )
        manifest["deployment_revision"] = subprocess.run(
            ["git", "-C", str(root), "rev-parse", "HEAD"], check=True, capture_output=True, text=True,
        ).stdout.strip()
        # Retain reports and logs, not raw frames or secrets.
        (output / "evidence").mkdir()
        if args.gpu_evidence:
            gpu_output = output / "evidence/gpu-model-tests"
            gpu_output.mkdir()
            for file in args.gpu_evidence.parent.iterdir():
                if file.is_file() and file.suffix in {".json", ".log", ".npy"}:
                    shutil.copyfile(file, gpu_output / file.name)
        for file in args.acceptance.parent.rglob("*"):
            if file.is_file() and file.suffix in {".json", ".xml", ".log"} and "site" not in file.relative_to(args.acceptance.parent).parts:
                target = output / "evidence" / file.relative_to(args.acceptance.parent)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(file, target)
        if args.archive_images:
            archive = output / "runtime-images.tar"
            subprocess.run(["docker", "image", "save", "-o", str(archive),
                            *[image["tag"] for image in manifest["images"].values()]],
                           check=True, timeout=900)
            manifest["image_archive"] = {"path": archive.name, "sha256": sha256(archive)}
        for info in manifest["images"].values():
            current = subprocess.run(
                ["docker", "image", "inspect", "--format", "{{.Id}}", info["tag"]],
                check=True, text=True, capture_output=True,
            ).stdout.strip()
            if current != info["id"]:
                raise ValueError(f"Image tag changed while freezing candidate: {info['tag']}")
        (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        checksums = []
        for file in sorted(output.rglob("*")):
            if file.is_file():
                checksums.append(f"{sha256(file)}  {file.relative_to(output)}")
        (output / "SHA256SUMS").write_text("\n".join(checksums) + "\n")
        print(f"Frozen candidate: {output}; not authorization to cut over or distribute")
        return 0
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(f"Release bundle failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
