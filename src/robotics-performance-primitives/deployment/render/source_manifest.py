# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Single source of workspace repositories and deployment pins (runtime.sources.yaml)."""

from dataclasses import dataclass
from pathlib import Path, PurePosixPath
import re
import subprocess
from typing import Any

from deployment.render.camera_config import ConfigurationError, load_mapping

SCHEMA_VERSION = 1
SOURCE_SECTIONS = ("sources",)
_SHA = re.compile(r"[0-9a-f]{40}")
# A branch name: a git ref component path without the characters git forbids.
_BRANCH = re.compile(r"[A-Za-z0-9][A-Za-z0-9._/-]*")
_REPOSITORY_KEYS = {"path", "url", "revision"}
_SOURCE_KEYS = {"repository", "directory", "files"}


def _is_safe_relpath(value: object) -> bool:
    if not isinstance(value, str) or not value:
        return False
    parsed = PurePosixPath(value)
    return not (parsed.is_absolute() or ".." in parsed.parts
                or value.startswith("-") or "\0" in value)


def is_revision(value: object) -> bool:
    """True for a full commit SHA or a branch name, which resolves to the branch head."""
    if not isinstance(value, str):
        return False
    if _SHA.fullmatch(value):
        return True
    return (_BRANCH.fullmatch(value) is not None and ".." not in value
            and not value.endswith((".", "/", ".lock")) and "//" not in value)


def resolve_revision(repository: Path, revision: str) -> str:
    """Full commit SHA of a pin in a local checkout.

    `HEAD` resolves to the checkout's current commit. A branch name resolves to its head on
    origin (the remote-tracking ref after a fetch), and to the local branch when origin has
    none. A SHA must exist in the checkout.
    """
    if not is_revision(revision):
        raise ConfigurationError(f"{revision!r} is not a commit SHA or a branch name")
    refs = [revision] if revision == "HEAD" or _SHA.fullmatch(revision) else [
        f"refs/remotes/origin/{revision}", f"refs/heads/{revision}"]
    for ref in refs:
        completed = subprocess.run(
            ["git", "-C", str(repository), "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"],
            capture_output=True, text=True, check=False)
        if completed.returncode == 0 and completed.stdout.strip():
            return completed.stdout.strip()
    raise ConfigurationError(
        f"{repository}: revision {revision} is not in the checkout; fetch origin or update the pin")


@dataclass(frozen=True)
class Manifest:
    """Parsed and validated manifest; repository paths resolve against its root."""

    path: Path
    data: dict[str, Any]

    @property
    def root(self) -> Path:
        """Workspace root: `root` in the manifest, relative to the manifest file."""
        return (self.path.parent / self.data["root"]).resolve()

    def repository(self, name: str) -> dict[str, Any]:
        """Repository entry by name."""
        try:
            return self.data["repositories"][name]
        except KeyError as error:
            raise ConfigurationError(f"unknown repository: {name}") from error

    def repository_path(self, name: str) -> Path:
        """Absolute checkout path of a repository."""
        return (self.root / self.repository(name)["path"]).resolve()

    def sources(self, section: str = "sources") -> dict[str, dict[str, Any]]:
        """Sources of a section with revision, checkout path, and repo-relative files resolved."""
        resolved = {}
        for name, spec in self.data[section].items():
            repo_name = spec.get("repository")
            if repo_name is None:
                path = self.root
                revision = "HEAD"
                directory = spec["directory"]
            else:
                repository = self.repository(repo_name)
                path = self.repository_path(repo_name)
                revision = repository["revision"]
                directory = spec.get("directory", ".")
            raw_files = spec.get("files")
            if raw_files is None:
                files = [directory]
            elif directory == ".":
                files = list(raw_files)
            else:
                files = [f"{directory}/{entry}" for entry in raw_files]
            resolved[name] = {
                "revision": revision,
                "directory": directory,
                "files": files,
                "path": path,
            }
        return resolved

    def source_paths(self, section: str = "sources") -> dict[str, Path]:
        """Checkout path for each source name (used for `git archive` exports)."""
        return {name: spec["path"] for name, spec in self.sources(section).items()}

    def source_dir(self, name: str, section: str = "sources") -> Path:
        """Absolute directory of a source within its repository checkout."""
        spec = self.sources(section)[name]
        return (spec["path"] / spec["directory"]).resolve()


def load_manifest(path: Path) -> Manifest:
    """Load and validate the manifest; every reference must resolve."""
    data = load_mapping(path)
    if type(data.get("schema_version")) is not int or data["schema_version"] != SCHEMA_VERSION:
        raise ConfigurationError(f"{path}: unsupported schema_version")
    if not isinstance(data.get("root"), str) or not data["root"]:
        raise ConfigurationError(f"{path}: root must be a relative path")
    repositories = data.get("repositories")
    if not isinstance(repositories, dict) or not repositories:
        raise ConfigurationError(f"{path}: repositories must be a non-empty mapping")
    for name, repository in repositories.items():
        if not isinstance(repository, dict) or set(repository) != _REPOSITORY_KEYS:
            raise ConfigurationError(f"{path}: repository {name} needs {sorted(_REPOSITORY_KEYS)}")
        if not isinstance(repository["url"], str) or not repository["url"].startswith("https://"):
            raise ConfigurationError(f"{path}: repository {name} needs an https url")
        if not _is_safe_relpath(repository["path"]):
            raise ConfigurationError(f"{path}: repository {name} needs a safe relative path")
        if not is_revision(repository["revision"]):
            raise ConfigurationError(
                f"{path}: repository {name} revision must be a full commit SHA or a branch name")
    for section in SOURCE_SECTIONS:
        sources = data.get(section, {})
        if not isinstance(sources, dict):
            raise ConfigurationError(f"{path}: {section} must be a mapping")
        for name, spec in sources.items():
            if not isinstance(spec, dict) or not set(spec) <= _SOURCE_KEYS:
                raise ConfigurationError(
                    f"{path}: {section}.{name} has unknown keys; allowed: {sorted(_SOURCE_KEYS)}")
            repo_name = spec.get("repository")
            if repo_name is not None and repo_name not in repositories:
                raise ConfigurationError(f"{path}: {section}.{name} names an unknown repository")
            directory = spec.get("directory")
            if repo_name is None:
                if not _is_safe_relpath(directory) or directory == ".":
                    raise ConfigurationError(
                        f"{path}: {section}.{name} needs a monorepo directory")
            elif directory is not None and not _is_safe_relpath(directory):
                raise ConfigurationError(f"{path}: {section}.{name} has an invalid directory")
            if "files" in spec:
                files = spec["files"]
                if (not isinstance(files, list) or not files
                        or not all(_is_safe_relpath(entry) for entry in files)):
                    raise ConfigurationError(
                        f"{path}: {section}.{name} needs a non-empty relative files list")
    if not isinstance(data.get("families"), dict):
        raise ConfigurationError(f"{path}: families must be a mapping")
    for family_name, family_spec in data["families"].items():
        if not isinstance(family_spec, dict):
            raise ConfigurationError(f"{path}: families.{family_name} must be a mapping")
    return Manifest(path=path, data=data)
