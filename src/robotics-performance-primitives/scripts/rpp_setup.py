#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Bootstrap and update the RPP workspace."""

from __future__ import annotations

import argparse
import importlib.util
import os
import re
import shutil
import subprocess
import sys
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path


class Colors:
    """Terminal color escape sequences used by setup logging."""

    RED = "\033[0;31m"
    GREEN = "\033[0;32m"
    YELLOW = "\033[1;33m"
    BLUE = "\033[0;34m"
    NC = "\033[0m"


@dataclass
class Config:
    """Paths and constants used by the RPP workspace setup."""

    script_dir: Path
    devcontainer_dir: Path
    rpp_dir: Path
    image_name: str = "rpp-dev:0.1.0"


@dataclass
class Options:
    """Command-line options for workspace setup."""

    update: bool
    prebuild: bool
    no_cache: bool = False
    site: str = "sim-manipulation"
    keep_unused: bool = False
    accept_model_license: str = ""
    no_start: bool = False


@dataclass
class SetupSummary:
    """Counters and selected values reported at the end of setup."""

    third_party_count: int = 0
    docker_image_built: bool = False
    site_name: str = ""
    dev_container: str = ""


@dataclass
class UpdateSummary:
    """Counters reported after updating downloaded repositories."""

    discovered: int = 0
    updated: int = 0
    unchanged: int = 0
    skipped: int = 0
    stashed: int = 0
    failed: int = 0


def info(message: str) -> None:
    """Print an informational setup message."""

    print(f"{Colors.BLUE}[RPP]{Colors.NC} {message}")


def ok(message: str) -> None:
    """Print a successful setup message."""

    print(f"{Colors.GREEN}[RPP]{Colors.NC} {message}")


def warn(message: str) -> None:
    """Print a warning setup message."""

    print(f"{Colors.YELLOW}[RPP]{Colors.NC} {message}")


def err(message: str) -> None:
    """Print an error setup message."""

    print(f"{Colors.RED}[RPP]{Colors.NC} {message}", file=sys.stderr)


def main() -> int:
    """Run the RPP workspace setup command."""

    config = _make_config()
    options = _parse_args()
    setup_summary = SetupSummary()
    update_summary = UpdateSummary()

    _check_prerequisites()
    _load_accelerator_environment(config)

    config.rpp_dir.mkdir(parents=True, exist_ok=True)

    if options.update:
        info("First-party RPP components live in this monorepo (update them with `git pull`).")
        info("Updating downloaded third-party repositories under rpp/third_party/ ...")
        _update_repositories(config, update_summary)
    else:
        site_dir, repos_file = _site_import_list(config, options.site)
        setup_summary.site_name = options.site
        setup_summary.third_party_count = _count_git_repositories(repos_file)
        _import_repositories(config, setup_summary, repos_file)
        _pin_existing_repositories(config, repos_file)
        if not options.keep_unused:
            _prune_checkouts(config, _keep_keys(repos_file))

    _remove_legacy_colcon_defaults()
    _ignore_shadowing_vendored_packages(config)
    if not options.update and not _seed_site(config, site_dir, setup_summary):
        return 1

    demo = not options.update and _site_is_simulated(site_dir / "site.yaml")
    if demo:
        if not _run_demo(config, options, site_dir):
            return 1
    elif options.prebuild:
        _prebuild_image(config, setup_summary, no_cache=options.no_cache)
    else:
        info("Skipping Docker prebuild. Use --prebuild to build the image now.")
        info("VS Code will build the image automatically on first reopen in container.")

    _print_summary(options, setup_summary, update_summary)

    if options.update and update_summary.failed > 0:
        return 1
    return 0


def _make_config() -> Config:
    script_dir = Path(__file__).resolve().parents[1]
    return Config(
        script_dir=script_dir,
        devcontainer_dir=script_dir / ".devcontainer",
        rpp_dir=script_dir / "rpp",
    )


def _parse_args() -> Options:
    parser = argparse.ArgumentParser(
        description="Bootstrap or update the RPP workspace.",
    )
    parser.add_argument(
        "--update",
        action="store_true",
        help="update downloaded repositories from origin",
    )
    parser.add_argument(
        "--prebuild",
        action="store_true",
        help="build the dev container Docker image after repository setup",
    )
    parser.add_argument(
        "--no-cache",
        action="store_true",
        help="with --prebuild, build the image without the Docker layer cache",
    )
    parser.add_argument(
        "--site",
        default="sim-manipulation",
        help="site to set up: sites/<name>/site.yaml, created from deployment/config/site.<name>.example.yaml. "
             "A site with profiles imports only its repositories; sim-dev (no profiles) imports the full set "
             "for development (default: sim-manipulation)",
    )
    parser.add_argument(
        "--keep-unused",
        action="store_true",
        help="keep checkouts under rpp/ that the site does not use (default: remove clean ones)",
    )
    parser.add_argument(
        "--accept-model-license",
        choices=[SEMANTIC_MODEL_LICENSE],
        help="accept the AGPL-3.0 license of the YOLO26 models without the interactive prompt",
    )
    parser.add_argument(
        "--no-start",
        action="store_true",
        help=argparse.SUPPRESS,
    )
    args = parser.parse_args()
    return Options(update=args.update, prebuild=args.prebuild, no_cache=args.no_cache,
                   site=args.site, keep_unused=args.keep_unused,
                   accept_model_license=args.accept_model_license or "", no_start=args.no_start)


def _check_prerequisites() -> None:
    required_tools = {
        "git": "git",
        "git-lfs": "git-lfs (sudo apt install git-lfs)",
        "vcs": "vcs (pip install vcstool)",
        "docker": "docker (https://docs.docker.com/engine/install/ubuntu/)",
    }
    missing = [label for command, label in required_tools.items() if shutil.which(command) is None]

    if missing:
        err("Missing required tools:")
        for tool in missing:
            err(f"  - {tool}")
        raise SystemExit(1)


def _load_accelerator_environment(config: Config) -> None:
    helper = config.script_dir / "scripts" / "rpp_update_accel_env.sh"
    result = _run(
        [str(helper), "--quiet", "--export"],
        cwd=config.script_dir,
        capture=True,
        check=True,
    )

    for line in result.stdout.splitlines():
        if not line.startswith("export ") or "=" not in line:
            continue
        key, value = line.removeprefix("export ").split("=", 1)
        os.environ[key] = value

    info(
        "Accelerator device GIDs: "
        f"ACCEL_GID={os.environ.get('ACCEL_GID', '<missing>')} "
        f"DRI_GID={os.environ.get('DRI_GID', '<missing>')}"
    )


def _count_git_repositories(repos_file: Path) -> int:
    if not repos_file.is_file():
        return 0
    lines = repos_file.read_text(encoding="utf-8").splitlines()
    return sum(1 for line in lines if "type: git" in line)


def _import_repositories(config: Config, summary: SetupSummary, site_repos: Path) -> None:
    if _count_git_repositories(site_repos) == 0:
        info(f"Site {summary.site_name} needs no external third-party repositories.")
        return
    info(f"Importing third-party repositories of site {summary.site_name} ...")
    _vcs_import(config.rpp_dir, site_repos, config.script_dir)
    ok(f"Imported {summary.third_party_count} third-party repositories of {summary.site_name} into rpp/third_party/.")


_PINNED_VERSION = re.compile(r"^    version: (\S+)$")
_FULL_SHA = re.compile(r"[0-9a-f]{40}")
_ENTRY_KEY = re.compile(r"^  (\S.*):$")


def _pinned_versions(repos_file: Path) -> dict[str, str]:
    """Read repository keys and pinned revisions from a generated import list."""
    pins: dict[str, str] = {}
    key = None
    for line in repos_file.read_text(encoding="utf-8").splitlines():
        entry = _ENTRY_KEY.match(line)
        if entry:
            key = entry.group(1)
            continue
        version = _PINNED_VERSION.match(line)
        if version and key is not None:
            pins[key] = version.group(1)
    return pins


def _resolve_pin(repo_path: Path, version: str) -> str | None:
    """Commit of a pin in a checkout: a full SHA, or a branch head (origin first, then local)."""
    refs = [version] if _FULL_SHA.fullmatch(version) else [
        f"refs/remotes/origin/{version}", f"refs/heads/{version}"]
    for ref in refs:
        result = _git(repo_path, ["rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"], capture=True)
        if result.returncode == 0 and result.stdout.strip():
            return result.stdout.strip()
    return None


def _pin_existing_repositories(config: Config, site_repos: Path) -> None:
    """Move existing checkouts to their pinned revision; never discard local changes.

    A branch pin is the branch head on origin, so it is fetched before it is resolved.
    """
    if not site_repos.is_file():
        return
    for key, version in _pinned_versions(site_repos).items():
        repo_path = config.rpp_dir / key
        if not (repo_path / ".git").exists():
            continue
        if not _FULL_SHA.fullmatch(version):
            _git(repo_path, ["fetch", "--quiet", "origin"])
        commit = _resolve_pin(repo_path, version)
        if commit is None:
            _git(repo_path, ["fetch", "--quiet", "origin"])
            commit = _resolve_pin(repo_path, version)
        if commit is None:
            err(f"{key}: pinned revision {version} is not in the checkout or on origin.")
            continue
        if _git_text(repo_path, ["rev-parse", "HEAD"]) == commit:
            continue
        if _git_text(repo_path, ["status", "--porcelain"]):
            warn(f"{key} has local changes; not moving it to {version} ({commit[:9]}).")
            continue
        if _git(repo_path, ["checkout", "--quiet", "--detach", commit]).returncode != 0:
            err(f"Could not check out {commit[:9]} in {key}.")
            continue
        ok(f"{key} is at its pinned revision {version} ({commit[:9]}).")

def _without_workspace(text: str) -> str:
    """Drop the workspace entry: it is this checkout, not a repository to clone into rpp/."""
    kept, skipping = [], False
    for line in text.splitlines(keepends=True):
        if re.match(r"^  workspace:\s*$", line):
            skipping = True
            continue
        if skipping and re.match(r"^  \S", line):
            skipping = False
        if not skipping:
            kept.append(line)
    return "".join(kept)


def _vcs_import(target_dir: Path, repos_file: Path, cwd: Path, skip_workspace: bool = False) -> None:
    text = repos_file.read_text(encoding="utf-8")
    if skip_workspace:
        text = _without_workspace(text)
    subprocess.run(
        ["vcs", "import", str(target_dir), "--recursive"],
        cwd=cwd,
        input=text,
        text=True,
        check=True,
    )


# Third-party checkouts ignored during colcon builds:
# - realtime_tools: franka_ros2 bundles 3.10, which shadows Jazzy's >= 3.13.
# - franka_gazebo: unused Gazebo Harmonic packages (RPP uses MuJoCo/PyBullet + SAPIEN).
SHADOWING_VENDORED_PACKAGES = (
    Path("third_party/franka-ros2/realtime_tools"),
    Path("third_party/franka-ros2/franka_gazebo"),
)


def _ignore_shadowing_vendored_packages(config: Config) -> None:
    for relative in SHADOWING_VENDORED_PACKAGES:
        package_dir = config.rpp_dir / relative
        if not package_dir.is_dir():
            continue
        (package_dir / "COLCON_IGNORE").touch()
        repo = Path(_git_text(package_dir, ["rev-parse", "--show-toplevel"]))
        exclude = repo / ".git" / "info" / "exclude"
        entry = f"/{package_dir.relative_to(repo).as_posix()}/COLCON_IGNORE"
        lines = exclude.read_text(encoding="utf-8").splitlines() if exclude.is_file() else []
        if entry not in lines:
            exclude.parent.mkdir(parents=True, exist_ok=True)
            with exclude.open("a", encoding="utf-8") as stream:
                stream.write(f"{entry}\n")
        ok(f"Ignoring bundled {relative} in favour of the ROS distribution package.")


def _update_repositories(config: Config, summary: UpdateSummary) -> None:
    repos = _discover_existing_repositories(config)
    summary.discovered = len(repos)

    if not repos:
        warn("No downloaded git repositories found under rpp/.")
        return

    info(f"Found {summary.discovered} downloaded git repositories under rpp/.")
    for repo_path in repos:
        _update_one_repository(repo_path, config, summary)


def _discover_existing_repositories(config: Config) -> list[Path]:
    third_party_dir = config.rpp_dir / "third_party"
    if not third_party_dir.is_dir():
        return []

    info("Discovering downloaded third-party repositories with vcs ...")
    result = _run(
        ["vcs", "custom", "--git", "--repos", "rpp/third_party", "--args", "status", "--short"],
        cwd=config.script_dir,
        capture=True,
        check=False,
    )

    repos: set[Path] = set()
    for line in result.stdout.splitlines():
        if line.endswith(" (git)") and not line.startswith("="):
            repos.add(config.script_dir / line.removesuffix(" (git)"))
    return sorted(repos)


def _update_one_repository(repo_path: Path, config: Config, summary: UpdateSummary) -> None:
    repo_name = repo_path.relative_to(config.rpp_dir).as_posix()
    info(f"Checking {repo_name} ...")

    if not _git(repo_path, ["remote", "get-url", "origin"], capture=True).returncode == 0:
        warn(f"Skipping {repo_name}: no origin remote configured.")
        summary.skipped += 1
        return

    branch = _git_text(repo_path, ["symbolic-ref", "--short", "-q", "HEAD"])
    if not branch:
        warn(f"Skipping {repo_name}: checkout is detached, so no branch can be pulled.")
        summary.skipped += 1
        return

    if _git(repo_path, ["fetch", "--prune", "origin"]).returncode != 0:
        err(f"Failed to fetch {repo_name} from origin.")
        summary.failed += 1
        return

    upstream_ref = _origin_upstream_ref(repo_path, branch)
    if not upstream_ref:
        warn(f"Skipping {repo_name}: no origin branch found for {branch}.")
        summary.skipped += 1
        return

    behind_count = _git_int(repo_path, ["rev-list", "--count", f"HEAD..{upstream_ref}"])
    if behind_count == 0:
        ok(f"{repo_name} is already up to date with {upstream_ref}.")
        summary.unchanged += 1
        return

    ahead_count = _git_int(repo_path, ["rev-list", "--count", f"{upstream_ref}..HEAD"])
    if ahead_count > 0:
        warn(
            f"Skipping {repo_name}: {ahead_count} local commit(s) and "
            f"{behind_count} upstream commit(s) would require a merge or rebase."
        )
        summary.skipped += 1
        return

    stashed = _stash_if_dirty(repo_path, repo_name, summary)
    if stashed is None:
        return

    remote_branch = upstream_ref.removeprefix("origin/")
    pull_ok = _pull_repository(repo_path, repo_name, remote_branch, behind_count, summary)

    if stashed:
        _restore_stash(repo_path, repo_name, summary)

    if not pull_ok:
        return


def _origin_upstream_ref(repo_path: Path, branch: str) -> str:
    upstream_ref = _git_text(
        repo_path,
        ["rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{u}"],
    )
    if upstream_ref.startswith("origin/"):
        return upstream_ref

    fallback_ref = f"origin/{branch}"
    result = _git(repo_path, ["rev-parse", "--verify", "--quiet", fallback_ref], capture=True)
    if result.returncode == 0:
        return fallback_ref
    return ""


def _stash_if_dirty(repo_path: Path, repo_name: str, summary: UpdateSummary) -> bool | None:
    dirty_status = _git_text(repo_path, ["status", "--porcelain"])
    if not dirty_status:
        return False

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    stash_message = f"rpp setup update: {repo_name} {timestamp}"
    info(f"{repo_name} has local changes; stashing before pull.")
    result = _git(repo_path, ["stash", "push", "--include-untracked", "-m", stash_message])
    if result.returncode != 0:
        err(f"Failed to stash local changes in {repo_name}.")
        summary.failed += 1
        return None

    summary.stashed += 1
    return True


def _pull_repository(
    repo_path: Path,
    repo_name: str,
    remote_branch: str,
    behind_count: int,
    summary: UpdateSummary,
) -> bool:
    info(f"Updating {repo_name}: pulling {behind_count} commit(s) from origin/{remote_branch}.")
    result = _git(repo_path, ["pull", "--ff-only", "origin", remote_branch])
    if result.returncode == 0:
        summary.updated += 1
        ok(f"Updated {repo_name}.")
        return True

    err(f"Failed to pull {repo_name} from origin/{remote_branch}.")
    summary.failed += 1
    return False


def _restore_stash(repo_path: Path, repo_name: str, summary: UpdateSummary) -> None:
    info(f"Restoring stashed local changes in {repo_name}.")
    result = _git(repo_path, ["stash", "pop"])
    if result.returncode == 0:
        ok(f"Restored local changes in {repo_name}.")
        return

    err(f"Stash pop failed in {repo_name}; resolve conflicts there before continuing.")
    summary.failed += 1


def _remove_legacy_colcon_defaults() -> None:
    # Earlier setups installed RPP base paths here; plain `colcon build` must not need them.
    path = Path.home() / ".colcon" / "defaults.yaml"
    if path.is_file() and "src/rpp" in path.read_text(encoding="utf-8"):
        path.unlink()
        ok(f"Removed legacy RPP colcon defaults {path}")


def _site_import_list(config: Config, site_name: str) -> tuple[Path, Path]:
    """Create sites/<name> if needed and return its directory and generated import list."""
    if not re.fullmatch(r"[a-z][a-z0-9-]*", site_name):
        err(f"Invalid site name '{site_name}': use lowercase letters, digits and hyphens.")
        raise SystemExit(1)
    site_dir = config.script_dir / "sites" / site_name
    site_file = site_dir / "site.yaml"
    if not site_file.is_file():
        template = config.script_dir / "deployment" / "config" / f"site.{site_name}.example.yaml"
        if not template.is_file():
            err(f"No site '{site_name}': create {site_file} or use a template name from deployment/config/.")
            raise SystemExit(1)
        site_dir.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(template, site_file)
        ok(f"Created sites/{site_name}/site.yaml from {template.name}.")
        if _site_is_simulated(site_file):
            site_file.write_text(_fill_host_values(site_file), encoding="utf-8")
    repos_file = site_dir / "repos.repos"
    repos_file.unlink(missing_ok=True)
    result = _run([sys.executable, "-m", "deployment.render.site_repos",
                   "--site", str(site_file.relative_to(config.script_dir)),
                   "--output", str(repos_file.relative_to(config.script_dir))],
                  cwd=config.script_dir, capture=True)
    if result.returncode != 0 or not repos_file.is_file():
        err(f"Could not read the repositories of sites/{site_name}/site.yaml.")
        print(result.stderr, file=sys.stderr, end="")
        raise SystemExit(1)
    return site_dir, repos_file


def _site_is_simulated(site_file: Path) -> bool:
    """True when the site file declares hardware: simulated."""
    if not site_file.is_file():
        return False
    for line in site_file.read_text(encoding="utf-8").splitlines():
        if line.startswith("hardware:"):
            return line.split(":", 1)[1].strip().strip("\"'") == "simulated"
    return False


def _seed_site(config: Config, site_dir: Path, summary: SetupSummary) -> bool:
    """Seed the site's config bundle and, for a site with a development section, its dev container."""
    rel = site_dir.relative_to(config.script_dir)
    bundle = site_dir / "bundle"
    # prepare_site writes sources.json last, so its presence marks a complete bundle.
    if bundle.exists() and not (bundle / "sources.json").is_file():
        err(f"{rel}/bundle is incomplete (no sources.json), probably from an interrupted seed.")
        err(f"Move {rel}/bundle aside, then re-run this script to seed it again.")
        return False
    if not bundle.is_dir():
        info(f"Seeding {rel}/bundle from the pinned repositories ...")
        simulated = _site_is_simulated(site_dir / "site.yaml")
        staging = site_dir / "bundle.partial"
        shutil.rmtree(staging, ignore_errors=True)
        command = [sys.executable, "-m", "deployment.render.prepare_site", "--output",
                   str(staging.relative_to(config.script_dir))]
        if simulated:
            command.append("--simulation")
        result = _run(command, cwd=config.script_dir, capture=True)
        print(result.stdout.replace(str(staging.relative_to(config.script_dir)), str(rel / "bundle")), end="")
        if result.returncode != 0:
            shutil.rmtree(staging, ignore_errors=True)
            err(f"Could not seed {rel}/bundle. Check that the repositories it needs are imported.")
            print(result.stderr, file=sys.stderr, end="")
            return False
        staging.rename(bundle)
    site_file = site_dir / "site.yaml"
    if not re.search(r"^development:", site_file.read_text(encoding="utf-8"), flags=re.M):
        return True
    # The dev container build reads the pinned sources from build/source-contexts; export them now.
    exported = _run([sys.executable, "-m", "deployment.build.build_runtime", "--family", "dev", "--verify-only"],
                    cwd=config.script_dir, capture=True)
    if exported.returncode != 0:
        err("Could not export the dev container sources (build_runtime --family dev --verify-only).")
        print(exported.stderr, file=sys.stderr, end="")
        return False
    result = _run([sys.executable, "-m", "deployment.render.devcontainer",
                   "--site", str(rel / "site.yaml"), "--output-root", str(config.script_dir)],
                  cwd=config.script_dir, capture=True)
    print(result.stdout, end="")
    print(result.stderr, file=sys.stderr, end="")
    if result.returncode != 0:
        err(f"Could not render the dev container from {rel}/site.yaml.")
        return False
    summary.dev_container = f".devcontainer/{read_project(site_file)}/devcontainer.json"
    ok(f"Dev container configuration rendered from {rel}/site.yaml.")
    return True


def read_project(site_file: Path) -> str:
    """The project name of a site file, which names its dev container folder."""
    match = re.search(r"^project:\s*(\S+)", site_file.read_text(encoding="utf-8"), flags=re.M)
    return match.group(1) if match else "site"


def _keep_keys(site_repos: Path) -> set[str]:
    """Checkout paths (relative to rpp/) that the active third-party import list provides."""
    if not site_repos.is_file():
        return set()
    return set(_pinned_versions(site_repos))


def _checkout_has_local_work(repo: Path) -> bool:
    """Return True when a third-party checkout has local work or cannot be inspected safely."""
    for args in (["status", "--porcelain"], ["stash", "list"]):
        result = _git(repo, args, capture=True)
        if result.returncode != 0 or result.stdout.strip():
            return True
    head_ok = _git(repo, ["rev-parse", "--verify", "HEAD"], capture=True).returncode == 0
    log_args = ["log", "--branches"]
    if head_ok:
        log_args.append("HEAD")
    log_args.extend(["--not", "--remotes", "--tags", "--oneline"])
    unpushed = _git(repo, log_args, capture=True)
    return unpushed.returncode != 0 or bool(unpushed.stdout.strip())


def _prune_checkouts(config: Config, keep: set[str]) -> None:
    """Remove clean third-party checkouts under rpp/third_party/ not used by the site.

    First-party components live directly in this monorepo and are never touched.
    """
    third_party_dir = config.rpp_dir / "third_party"
    if not third_party_dir.is_dir():
        return
    seen_repos: list[Path] = []
    for git_entry in sorted(third_party_dir.rglob(".git")):
        repo = git_entry.parent
        if any(repo.is_relative_to(seen) for seen in seen_repos):
            continue
        seen_repos.append(repo)
        key = repo.relative_to(config.rpp_dir).as_posix()
        if key in keep:
            continue
        if _checkout_has_local_work(repo):
            warn(f"Keeping {key}: it has local changes, unpushed commits or stashes.")
            continue
        shutil.rmtree(repo)
        ok(f"Removed {key}: not used by this site.")


def _print_summary(
    options: Options,
    setup_summary: SetupSummary,
    update_summary: UpdateSummary,
) -> None:
    print("")
    print(f"{Colors.GREEN}==========================================================={Colors.NC}")
    if options.update:
        print(f"{Colors.GREEN}  RPP Workspace Update Complete{Colors.NC}")
    else:
        print(f"{Colors.GREEN}  RPP Workspace Setup Complete{Colors.NC}")
    print(f"{Colors.GREEN}==========================================================={Colors.NC}")
    print("")

    if options.update:
        print(f"  Repositories checked:   {update_summary.discovered} downloaded")
        print(f"  Repositories updated:   {update_summary.updated}")
        print(f"  Repositories current:   {update_summary.unchanged}")
        print(f"  Repositories skipped:   {update_summary.skipped}")
        print(f"  Repositories stashed:   {update_summary.stashed}")
        if update_summary.failed > 0:
            print(f"  Repositories failed:    {update_summary.failed}")
    else:
        print(f"  Third-party repos:      {setup_summary.third_party_count} imported")

    if setup_summary.site_name:
        print(f"  Site:                   sites/{setup_summary.site_name}/site.yaml")
    if setup_summary.dev_container:
        print(f"  Dev container:          {setup_summary.dev_container} (generated)")
    print("  Developer image recipe: deployment/images/dev.Dockerfile (family dev in runtime.sources.yaml)")
    if setup_summary.docker_image_built:
        print("  Docker image:           rpp-dev:0.1.0")
    print("")
    print("  Next steps:")
    if setup_summary.site_name == "sim-dev":
        print("    1. Open this folder in VS Code:       code .")
        print("    2. Reopen in Container:               Dev Containers: Reopen in Container")
        print("       (choose rpp-sim-dev if VS Code asks which configuration to use)")
        print("    3. Build inside the container:")
        print("         cd ~/rpp-ws && rosdep install --from-paths src --ignore-src -y")
        print("         colcon build && source install/setup.bash")
    elif setup_summary.site_name:
        site_flag = "" if setup_summary.site_name == "sim-manipulation" else f" --site {setup_summary.site_name}"
        print(f"    1. Start the simulated demo:          ./scripts/rpp_demo.py up{site_flag}")
        print(f"    2. Check running containers:          ./scripts/rpp_demo.py status{site_flag}")
        print(f"    3. Stop the simulated demo:           ./scripts/rpp_demo.py down{site_flag}")
    else:
        print("    1. Start the simulated demo:          ./scripts/rpp_demo.py up")
        print("    2. Stop the simulated demo:           ./scripts/rpp_demo.py down")
    print("")


def _first_output_line(command: list[str]) -> str:
    result = _run(command, capture=True)
    return result.stdout.splitlines()[0] if result.stdout.splitlines() else ""


def _git(
    repo_path: Path,
    args: list[str],
    capture: bool = False,
) -> subprocess.CompletedProcess[str]:
    return _run(["git", "-C", str(repo_path), *args], capture=capture)


def _git_text(repo_path: Path, args: list[str]) -> str:
    result = _git(repo_path, args, capture=True)
    return result.stdout.strip() if result.returncode == 0 else ""


def _git_int(repo_path: Path, args: list[str]) -> int:
    text = _git_text(repo_path, args)
    return int(text) if text else 0


def _prebuild_image(config: Config, summary: SetupSummary, no_cache: bool = False) -> None:
    """Build the developer image through the same family builder as the runtime images."""
    build_username = os.environ.get("USER") or "rpp_dev"
    if build_username == "rpp_dev":
        warn("USER is not set - defaulting to USERNAME=rpp_dev.")
        warn("The container user may not match your host user.")
    build_uid = str(os.getuid())
    info(f"Building the developer image '{config.image_name}' (family dev) ...")
    info(f"  USERNAME={build_username}  USER_UID={build_uid}")
    command = [sys.executable, "-m", "deployment.build.build_runtime", "--family", "dev",
               "--build-arg", f"USERNAME={build_username}", "--build-arg", f"USER_UID={build_uid}"]
    if no_cache:
        command.append("--no-cache")
    result = _run(command, cwd=config.script_dir)
    if result.returncode != 0:
        err("Could not build the developer image. Build its base families first (see the message above).")
        return
    summary.docker_image_built = True
    ok(f"Built {config.image_name}.")


def _run(
    command: list[str],
    cwd: Path | None = None,
    capture: bool = False,
    check: bool = False,
) -> subprocess.CompletedProcess[str]:
    stdout = subprocess.PIPE if capture else None
    stderr = subprocess.PIPE if capture else None
    result = subprocess.run(
        command,
        cwd=cwd,
        check=False,
        stdout=stdout,
        stderr=stderr,
        text=True,
    )
    if check and result.returncode != 0:
        if capture and result.stderr:
            print(result.stderr, file=sys.stderr, end="")
        raise subprocess.CalledProcessError(result.returncode, command)
    return result


SEMANTIC_MODEL_LICENSE = "AGPL-3.0"


def _set_yaml_scalar(text: str, path: list[str], value: object) -> str:
    """Replace the scalar at `path` in a YAML document and keep every other character, comments included."""
    import yaml

    node = yaml.compose(text)
    for key in path:
        if not isinstance(node, yaml.MappingNode):
            raise KeyError(".".join(path))
        mapping = {pair_key.value: pair_value for pair_key, pair_value in node.value}
        if key not in mapping:
            raise KeyError(".".join(path))
        node = mapping[key]
    if node.start_mark.line != node.end_mark.line:
        raise ValueError(f"{'.'.join(path)} must be a single-line value")
    quote = node.style if node.style in ("'", '"') else ""
    if isinstance(value, str) and not quote:
        quote = "'"
    lines = text.split("\n")
    line = lines[node.start_mark.line]
    replacement = f"{quote}{value}{quote}"
    lines[node.start_mark.line] = line[:node.start_mark.column] + replacement + line[node.end_mark.column:]
    return "\n".join(lines)


def _fill_host_values(site_file: Path) -> str:
    """Return the site file with this machine's user IDs, device groups and display written in."""
    import yaml

    text = site_file.read_text(encoding="utf-8")
    declared = yaml.safe_load(text)
    text = _set_yaml_scalar(text, ["user", "uid"], os.getuid())
    text = _set_yaml_scalar(text, ["user", "gid"], os.getgid())
    for accelerator, spec in declared.get("accelerators", {}).items():
        device = spec.get("device", "")
        if not device:
            continue
        if os.path.exists(device):
            text = _set_yaml_scalar(text, ["accelerators", accelerator, "group"], os.stat(device).st_gid)
            ok(f"{accelerator}: {device} is owned by group {os.stat(device).st_gid}.")
        elif spec.get("required", False):
            warn(f"{accelerator}: required device {device} is not on this host. Preflight will report it.")
    display = os.environ.get("DISPLAY", "")
    if display:
        text = _set_yaml_scalar(text, ["gui", "display"], display)
    else:
        warn("DISPLAY is not set. Set gui.display in the site file to your desktop session's display.")
    return text


def _install_site_files(config: Config, site_dir: Path) -> None:
    """Copy the loopback DDS profile and the desktop Xauthority into the site when they are missing."""
    dds = site_dir / "dds.xml"
    if not dds.exists():
        shutil.copyfile(config.script_dir / "deployment" / "config" / "cyclonedds.xml", dds)
        ok(f"Copied the loopback DDS profile to {dds.relative_to(config.script_dir)}.")
    secrets = site_dir / "bundle" / "secrets"
    target = secrets / "xauthority"
    if not target.exists():
        source = Path(os.environ.get("XAUTHORITY", Path.home() / ".Xauthority"))
        if source.is_file():
            secrets.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)
            os.chmod(target, 0o600)
            ok(f"Copied the desktop Xauthority to {target.relative_to(config.script_dir)}.")
        else:
            warn(f"No Xauthority file at {source}. The simulator window needs it to open on the desktop.")


def _check_demo_prerequisites() -> bool:
    """Report what the simulated demo needs that is not installed. Returns False when something is missing."""
    missing = []
    if _run(["docker", "info"], capture=True).returncode != 0:
        missing.append("a running Docker daemon that this user can reach (docker info fails)")
    if _run(["docker", "compose", "version"], capture=True).returncode != 0:
        missing.append("Docker Compose (docker compose version fails)")
    if importlib.util.find_spec("yaml") is None:
        missing.append("PyYAML (sudo apt install python3-yaml)")
    if missing:
        err("The simulated demo needs these before it can run:")
        for item in missing:
            err(f"  - {item}")
        return False
    if not os.environ.get("DISPLAY"):
        warn("DISPLAY is not set. The simulator and RViz windows need a desktop session.")
    return True


def _ensure_semantic_models(config: Config, options: Options, site_dir: Path) -> bool:
    """Generate the YOLO26 runtime models for the site once, after the license is accepted."""
    rel = site_dir.relative_to(config.script_dir)
    target = site_dir / "models" / "semantic"
    if (target / "_manifests").is_dir():
        ok(f"Semantic models are present in {rel}/models/semantic.")
        return True
    if options.accept_model_license != SEMANTIC_MODEL_LICENSE:
        if not sys.stdin.isatty():
            err(f"The YOLO26 models are {SEMANTIC_MODEL_LICENSE}. Re-run with --accept-model-license={SEMANTIC_MODEL_LICENSE}.")
            return False
        info(f"The semantic perception models (YOLO26) are generated from public checkpoints under the {SEMANTIC_MODEL_LICENSE} license.")
        answer = input(f"Type {SEMANTIC_MODEL_LICENSE} to accept the license and generate the models: ").strip()
        if answer != SEMANTIC_MODEL_LICENSE:
            err("The license was not accepted, so the semantic models were not generated.")
            return False
    info(f"Generating the semantic models in {rel}/models/semantic ...")
    result = _run(["bash", "deployment/scripts/generate_semantic_models.sh",
                   f"--accept-model-license={SEMANTIC_MODEL_LICENSE}",
                   "--output", str(target.relative_to(config.script_dir))],
                  cwd=config.script_dir)
    if result.returncode != 0 or not (target / "_manifests").is_dir():
        err("Could not generate the semantic models. Check the output above.")
        return False
    return True


def _families_for_compose(config: Config, compose_file: Path) -> list[str]:
    """Image families the rendered Compose file runs, plus the families they build on, in manifest order."""
    import yaml

    manifest = yaml.safe_load((config.script_dir / "deployment" / "runtime.sources.yaml").read_text(encoding="utf-8"))
    families = manifest["families"]
    images = set(re.findall(r"image:\s*rpp-([a-z0-9-]+):0\.1\.0", compose_file.read_text(encoding="utf-8")))
    needed = {name for name in images if name in families}
    pending = list(needed)
    while pending:
        for base in families[pending.pop()].get("images", {}).values():
            if base in families and base not in needed:
                needed.add(base)
                pending.append(base)
    return [name for name in families if name in needed]


def _run_demo(config: Config, options: Options, site_dir: Path) -> bool:
    """Build images, generate models, and render the Compose bundle for a simulated site."""
    rel = site_dir.relative_to(config.script_dir)
    if not _check_demo_prerequisites():
        return False
    _install_site_files(config, site_dir)

    rendered = site_dir / "rendered"
    shutil.rmtree(rendered, ignore_errors=True)
    info(f"Rendering the Compose bundle in {rel}/rendered ...")
    if _run([sys.executable, "-m", "deployment.render.compose", "--config", str(rel / "site.yaml"),
             "--output", str(rel / "rendered")], cwd=config.script_dir).returncode != 0:
        err(f"Could not render {rel}/site.yaml.")
        return False

    families = _families_for_compose(config, rendered / "compose.yaml")
    info("Building the image families the demo uses: " + ", ".join(families) + " (this takes a while the first time).")
    for family in families:
        info(f"Building the {family} image family ...")
        if _run([sys.executable, "-m", "deployment.build.build_runtime", "--family", family],
                cwd=config.script_dir).returncode != 0:
            err(f"The {family} image build failed. Check the output above, then re-run this script.")
            return False

    if not _ensure_semantic_models(config, options, site_dir):
        return False

    compose = str(rel / "rendered" / "compose.yaml")
    bringup = [sys.executable, "-m", "deployment.operate.bringup", "--compose", compose]
    if _run(bringup, cwd=config.script_dir).returncode != 0:
        err("The bring-up preview failed. Check the output above.")
        return False
    site_flag = "" if site_dir.name == "sim-manipulation" else f" --site {site_dir.name}"
    ok(f"Simulated demo is ready. Start it with: ./scripts/rpp_demo.py up{site_flag}")
    return True


if __name__ == "__main__":
    sys.exit(main())