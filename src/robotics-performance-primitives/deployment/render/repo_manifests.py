# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Emit the external third-party VCS import list from the source manifest."""

import argparse
from pathlib import Path
import subprocess
import sys

import yaml

from deployment.render.source_manifest import Manifest, load_manifest

DEFAULT_MANIFEST = Path(__file__).resolve().parents[1] / "runtime.sources.yaml"
# External upstream repositories the release images build from. First-party RPP
# components live directly in this monorepo under rpp/ and are not imported via vcstool.
RELEASE_HEADER = (
    "# External third-party import list generated from deployment/runtime.sources.yaml.\n"
    "# Import with: python3 -m deployment.render.repo_manifests | vcs import rpp\n"
    "# Each repository is pinned to the revision the release is built from.\n"
)


def _allowed_subpaths(manifest: Manifest, repository_name: str) -> set[str] | None:
    """Return allowed top-level entries for a repository, or None if the whole repo is used."""
    allowed: set[str] = set()
    matched = False
    for source in manifest.data["sources"].values():
        if source.get("repository") != repository_name:
            continue
        matched = True
        files = source.get("files")
        if not files:
            return None
        for entry in files:
            parts = Path(entry).parts
            if parts:
                allowed.add(parts[0])
    return allowed if matched else set()


def _exclude_from_git_status(repo_dir: Path, relative_entry: str) -> None:
    """Record a local marker path in the checkout's .git/info/exclude so git status stays clean."""
    result = subprocess.run(
        ["git", "-C", str(repo_dir), "rev-parse", "--git-path", "info/exclude"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0 or not result.stdout.strip():
        return
    exclude_path = Path(result.stdout.strip())
    if not exclude_path.is_absolute():
        exclude_path = repo_dir / exclude_path
    lines = exclude_path.read_text(encoding="utf-8").splitlines() if exclude_path.is_file() else []
    if relative_entry not in lines:
        exclude_path.parent.mkdir(parents=True, exist_ok=True)
        with exclude_path.open("a", encoding="utf-8") as stream:
            stream.write(f"{relative_entry}\n")


def ignore_unused_third_party_packages(manifest: Manifest,
                                       repo_root: Path | None = None) -> list[Path]:
    """Place COLCON_IGNORE in multi-package third-party subtrees not declared in runtime.sources.yaml.

    Prevents rosdep and colcon from pulling unused upstream dependencies (such as Gazebo, Robotiq,
    ZED, or shadowing realtime_tools) or building unused upstream packages in third-party checkouts.
    """
    base = (manifest.path.parent / manifest.data["root"]).resolve() if repo_root is None else repo_root.resolve()
    ignored: list[Path] = []
    for name, repository in manifest.data["repositories"].items():
        repo_dir = (base / repository["path"]).resolve()
        if not repo_dir.is_dir() or (repo_dir / "package.xml").is_file():
            continue
        allowed = _allowed_subpaths(manifest, name)
        if allowed is None:
            continue
        for child in sorted(repo_dir.iterdir()):
            if not child.is_dir() or child.name.startswith(".") or child.name in allowed:
                continue
            if not (child / "package.xml").is_file() and not any(child.rglob("package.xml")):
                continue
            (child / "COLCON_IGNORE").touch()
            _exclude_from_git_status(repo_dir, f"/{child.name}/COLCON_IGNORE")
            ignored.append(child.relative_to(base))
    return ignored


def module_repositories(manifest: Manifest) -> set[str]:
    """Return external repository names used by any image family."""
    names = set()
    for family in manifest.data["families"].values():
        for source in family["sources"]:
            repository = manifest.data["sources"][source].get("repository")
            if repository is not None:
                names.add(repository)
    return names


def import_key(repository: dict) -> str:
    """Return the vcstool import key relative to rpp/."""
    return Path(repository["path"]).relative_to("rpp").as_posix()


def render(manifest: Manifest, only: set[str] | None = None, header: str = RELEASE_HEADER) -> str:
    """Render the vcstool YAML import list for external third-party repositories."""
    selected = module_repositories(manifest) if only is None else only
    entries = {}
    for name, repository in manifest.data["repositories"].items():
        if name not in selected:
            continue
        entries[import_key(repository)] = {"type": "git", "url": repository["url"],
                                           "version": repository["revision"]}
    return header + yaml.safe_dump({"repositories": dict(sorted(entries.items()))}, sort_keys=False)


def main(argv: list[str] | None = None) -> int:
    """Print the third-party import list to stdout, or write it to --output."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--output", type=Path,
                        help="write the generated import list to this path instead of stdout")
    parser.add_argument("--ignore-unused", action="store_true",
                        help="mark unused multi-package third-party subtrees with COLCON_IGNORE")
    args = parser.parse_args(argv)
    manifest = load_manifest(args.manifest)
    if args.ignore_unused:
        for path in ignore_unused_third_party_packages(manifest):
            print(f"[RPP] Ignoring unused third-party subtree {path}.")
        return 0
    content = render(manifest)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(content, encoding="utf-8")
    else:
        sys.stdout.write(content)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
