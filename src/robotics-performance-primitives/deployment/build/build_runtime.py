# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Build runtime image families from pinned local repository exports."""

import argparse
import hashlib
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tarfile

from deployment.render.camera_config import ConfigurationError
from deployment.render.source_manifest import is_revision, load_manifest, resolve_revision

DEFAULT_SOURCES = Path(__file__).resolve().parents[1] / "runtime.sources.yaml"


REPO_ROOT = Path(__file__).resolve().parents[2]


def validate_source(name: str, spec: dict) -> None:
    """Validate a pinned source definition before any archive or Docker operation."""
    if (not isinstance(spec, dict) or not {"revision", "directory", "files"} <= set(spec)
            or set(spec) - {"revision", "directory", "files", "path"}):
        raise ConfigurationError(f"{name}: invalid source fields")
    if not is_revision(spec["revision"]):
        raise ConfigurationError(f"{name}: a full commit SHA or a branch name is required")
    if not isinstance(spec["files"], list) or not spec["files"]:
        raise ConfigurationError(f"{name}: nonempty export file list required")
    for value in [spec["directory"], *spec["files"]]:
        if not isinstance(value, str) or not value:
            raise ConfigurationError(f"{name}: paths must be nonempty strings")
        path_value = PurePosixPath(value)
        if (path_value.is_absolute() or ".." in path_value.parts
                or value.startswith("-") or "\0" in value):
            raise ConfigurationError(f"{name}: unsafe export path {value!r}")


def _git_common_dir(repository: Path) -> Path:
    """Resolve the git common directory (handles standalone, worktree, and nested repos)."""
    output = subprocess.run(
        ["git", "-C", str(repository), "rev-parse", "--git-common-dir"],
        check=True, capture_output=True, text=True,
    ).stdout.strip()
    git_dir = Path(output)
    return git_dir if git_dir.is_absolute() else (repository / git_dir).resolve()


def export_source(repository: Path, spec: dict, destination: Path) -> Path:
    """Export committed files; uncommitted changes never enter the image."""
    validate_source(destination.name, spec)
    revision = spec["revision"]
    subprocess.run(
        ["git", "-C", str(repository), "cat-file", "-e", f"{revision}^{{commit}}"], check=True,
    )
    destination.mkdir()
    archive = destination.parent / f"{destination.name}.tar"
    with archive.open("wb") as stream:
        subprocess.run(
            ["git", "-C", str(repository), "archive", "--format=tar", revision,
             "--", *spec["files"]],
            stdout=stream, check=True,
        )
    with tarfile.open(archive) as contents:
        contents.extractall(destination, filter="data")
    archive.unlink()
    git_common_dir: Path | None = None
    for exported in destination.rglob("*"):
        if not exported.is_file() or exported.is_symlink() or exported.stat().st_size > 1024:
            continue
        pointer = exported.read_bytes()
        if not pointer.startswith(b"version https://git-lfs.github.com/spec/v1\n"):
            continue
        match = re.search(rb"oid sha256:([0-9a-f]{64})\nsize ([0-9]+)", pointer)
        if match is None:
            raise ConfigurationError(f"Invalid LFS pointer: {exported.relative_to(destination)}")
        expected = match[1].decode()
        expected_size = int(match[2])
        candidate = repository / exported.relative_to(destination)
        if git_common_dir is None:
            git_common_dir = _git_common_dir(repository)
        lfs_object = git_common_dir / "lfs" / "objects" / expected[:2] / expected[2:4] / expected
        source_file = candidate if (candidate.is_file() and candidate.stat().st_size == expected_size) else lfs_object
        if not source_file.is_file() or source_file.stat().st_size != expected_size:
            raise ConfigurationError(f"Fetch the pinned LFS object for {candidate}")
        with source_file.open("rb") as handle:
            actual = hashlib.file_digest(handle, "sha256").hexdigest()
        if actual != expected:
            raise ConfigurationError(f"Pinned LFS object hash mismatch: {source_file}")
        shutil.copyfile(source_file, exported)
    context = destination / spec["directory"]
    if not context.is_dir():
        raise ConfigurationError(f"Missing exported context directory: {spec['directory']}")
    return context


def source_context_relpath(family: str, name: str) -> Path:
    """Repository-relative export of one pinned source; the developer container build reads it too."""
    return Path("build") / "source-contexts" / family / name


def source_context_dir(family: str, name: str) -> Path:
    return REPO_ROOT / source_context_relpath(family, name)


def main(argv: list[str] | None = None) -> int:
    """Build a selected family; application containers never build on startup."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sources", type=Path, default=DEFAULT_SOURCES,
                        help="single source manifest: repositories, sources and families")
    parser.add_argument("--family", required=True)
    parser.add_argument("--build-network", choices=["default", "host"], default="default")
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--build-arg", action="append", default=[], metavar="NAME=VALUE",
                        help="extra build argument, for example USERNAME=alice")
    parser.add_argument("--no-cache", action="store_true", help="build without the Docker layer cache")
    args = parser.parse_args(argv)
    try:
        manifest = load_manifest(args.sources)
        if args.family not in manifest.data["families"]:
            raise ConfigurationError("Unsupported image family")
        family = manifest.data["families"][args.family]
        # A family can build on other families' images (`images: {base: perception}`); those must exist.
        base_images = {}
        for key, name in (family.get("images") or {}).items():
            if name not in manifest.data["families"]:
                raise ConfigurationError(f"Family {args.family} names an unknown image family: {name}")
            base_images[f"RPP_{key.upper()}_IMAGE"] = f"rpp-{name}:0.1.0"
            if not args.verify_only and subprocess.run(
                    ["docker", "image", "inspect", f"rpp-{name}:0.1.0"],
                    capture_output=True).returncode != 0:
                raise ConfigurationError(f"Build the {name} family first: --family {name}")
        extra = []
        for pair in args.build_arg:
            if not re.fullmatch(r"[A-Z_][A-Z0-9_]*=.*", pair):
                raise ConfigurationError("--build-arg must be NAME=VALUE with an upper-case name")
            extra += ["--build-arg", pair]
        sources = manifest.sources()
        deployment = Path(__file__).resolve().parents[1]
        dockerfile = (deployment / family["dockerfile"]).resolve()
        if not dockerfile.is_relative_to(deployment / "images"):
            raise ConfigurationError("Image recipe must be inside deployment/images")
        command = ["docker", "build", "--network", args.build_network,
                   "--build-arg", "HTTP_PROXY", "--build-arg", "HTTPS_PROXY",
                   "--build-arg", "NO_PROXY", "-f", str(dockerfile),
                   "--target", family["target"], "-t", f"rpp-{args.family}:0.1.0"]
        for key, image in base_images.items():
            command += ["--build-arg", f"{key}={image}"]
        command += extra
        if args.no_cache:
            command.insert(2, "--no-cache")
        for name in family["sources"]:
            spec = sources[name]
            destination = source_context_dir(args.family, name)
            if destination.exists():
                shutil.rmtree(destination)
            destination.parent.mkdir(parents=True, exist_ok=True)
            # The exports sit inside the repository: keep colcon and rosdep from reading them as workspace packages.
            for marker in ("COLCON_IGNORE", "CATKIN_IGNORE"):
                (destination.parents[1] / marker).touch()
            # A branch pin is recorded as the commit it resolves to, so the image names its exact source.
            commit = resolve_revision(spec["path"], spec["revision"])
            context = export_source(spec["path"], {**spec, "revision": commit}, destination)
            command += ["--build-context", f"{name}={context}"]
            command += ["--label", f"rpp.source.{name}={commit}"]
            print(f"{name}: {spec['revision']} -> {commit}", flush=True)
        if not args.verify_only:
            subprocess.run([*command, str(deployment)], check=True)
        return 0
    except (ConfigurationError, OSError, ValueError, KeyError,
            subprocess.CalledProcessError, tarfile.TarError) as error:
        print(f"Runtime image build failed: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
