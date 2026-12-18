# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Emit the external third-party VCS import list from the source manifest."""

import argparse
from pathlib import Path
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
    args = parser.parse_args(argv)
    content = render(load_manifest(args.manifest))
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(content, encoding="utf-8")
    else:
        sys.stdout.write(content)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
