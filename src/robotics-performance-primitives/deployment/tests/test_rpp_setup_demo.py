# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Host-value and quick-test helpers in scripts/rpp_setup.py."""

import importlib.util
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
EXAMPLE = REPO / "deployment" / "config" / "site.sim-manipulation.example.yaml"


@pytest.fixture(scope="module")
def rpp_setup():
    spec = importlib.util.spec_from_file_location("rpp_setup", REPO / "scripts" / "rpp_setup.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_set_yaml_scalar_keeps_comments_and_quotes(rpp_setup):
    text = EXAMPLE.read_text(encoding="utf-8")
    updated = rpp_setup._set_yaml_scalar(text, ["gui", "display"], ":7")
    data = yaml.safe_load(updated)
    assert data["gui"]["display"] == ":7"
    assert "# the desktop session's DISPLAY" in updated
    assert updated.count("\n") == text.count("\n")


def test_set_yaml_scalar_missing_path_raises(rpp_setup):
    with pytest.raises(KeyError):
        rpp_setup._set_yaml_scalar(EXAMPLE.read_text(encoding="utf-8"), ["no", "such", "key"], 1)


def test_fill_host_values_writes_user_ids_groups_and_display(rpp_setup, tmp_path, monkeypatch):
    site = tmp_path / "site.yaml"
    site.write_text(EXAMPLE.read_text(encoding="utf-8"), encoding="utf-8")
    monkeypatch.setattr(rpp_setup.os, "getuid", lambda: 4242)
    monkeypatch.setattr(rpp_setup.os, "getgid", lambda: 4343)
    monkeypatch.setenv("DISPLAY", ":3")
    monkeypatch.setattr(rpp_setup.os.path, "exists", lambda path: path.startswith("/dev/dri"))
    real_stat = rpp_setup.os.stat
    monkeypatch.setattr(rpp_setup.os, "stat",
                        lambda path, *a, **k: type("S", (), {"st_gid": 555})() if str(path).startswith("/dev/dri")
                        else real_stat(path, *a, **k))

    data = yaml.safe_load(rpp_setup._fill_host_values(site))

    assert data["user"] == {"uid": 4242, "gid": 4343}
    assert data["gui"]["display"] == ":3"
    assert data["accelerators"]["gpu"]["group"] == 555
    assert data["accelerators"]["npu"]["group"] == 992  # /dev/accel/accel0 is absent here, so unchanged


def test_install_site_files_never_overwrites(rpp_setup, tmp_path, monkeypatch):
    config = rpp_setup.Config(script_dir=tmp_path, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    (tmp_path / "deployment" / "config").mkdir(parents=True)
    (tmp_path / "deployment" / "config" / "cyclonedds.xml").write_text("<new/>", encoding="utf-8")
    site = tmp_path / "sites" / "sim-manipulation"
    (site / "bundle" / "secrets").mkdir(parents=True)
    (site / "dds.xml").write_text("<mine/>", encoding="utf-8")
    (site / "bundle" / "secrets" / "xauthority").write_bytes(b"kept")
    xauth = tmp_path / "Xauthority"
    xauth.write_bytes(b"desktop")
    monkeypatch.setenv("XAUTHORITY", str(xauth))

    rpp_setup._install_site_files(config, site)

    assert (site / "dds.xml").read_text(encoding="utf-8") == "<mine/>"
    assert (site / "bundle" / "secrets" / "xauthority").read_bytes() == b"kept"


def test_install_site_files_copies_missing_files_with_private_mode(rpp_setup, tmp_path, monkeypatch):
    config = rpp_setup.Config(script_dir=tmp_path, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    (tmp_path / "deployment" / "config").mkdir(parents=True)
    (tmp_path / "deployment" / "config" / "cyclonedds.xml").write_text("<loopback/>", encoding="utf-8")
    site = tmp_path / "sites" / "sim-manipulation"
    (site / "bundle").mkdir(parents=True)
    xauth = tmp_path / "Xauthority"
    xauth.write_bytes(b"desktop")
    monkeypatch.setenv("XAUTHORITY", str(xauth))

    rpp_setup._install_site_files(config, site)

    assert (site / "dds.xml").read_text(encoding="utf-8") == "<loopback/>"
    copied = site / "bundle" / "secrets" / "xauthority"
    assert copied.read_bytes() == b"desktop"
    assert copied.stat().st_mode & 0o777 == 0o600


def test_models_are_not_generated_without_license_acceptance(rpp_setup, tmp_path, monkeypatch):
    config = rpp_setup.Config(script_dir=tmp_path, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    options = rpp_setup.Options(update=False, prebuild=False)
    site = tmp_path / "sites" / "sim-manipulation"
    monkeypatch.setattr(rpp_setup.sys.stdin, "isatty", lambda: False)
    calls = []
    monkeypatch.setattr(rpp_setup, "_run", lambda *a, **k: calls.append(a) or None)

    assert rpp_setup._ensure_semantic_models(config, options, site) is False
    assert calls == []


def test_models_present_skip_generation(rpp_setup, tmp_path, monkeypatch):
    config = rpp_setup.Config(script_dir=tmp_path, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    options = rpp_setup.Options(update=False, prebuild=False)
    site = tmp_path / "sites" / "sim-manipulation"
    (site / "models" / "semantic" / "_manifests").mkdir(parents=True)
    calls = []
    monkeypatch.setattr(rpp_setup, "_run", lambda *a, **k: calls.append(a) or None)

    assert rpp_setup._ensure_semantic_models(config, options, site) is True
    assert calls == []


def test_demo_builds_only_the_families_its_compose_runs(rpp_setup, tmp_path):
    config = rpp_setup.Config(script_dir=REPO, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    compose = tmp_path / "compose.yaml"
    compose.write_text("image: rpp-simulation:0.1.0\nimage: rpp-control:0.1.0\n"
                       "image: rpp-perception:0.1.0\nimage: rpp-ui:0.1.0\n", encoding="utf-8")
    assert rpp_setup._families_for_compose(config, compose) == ["ui", "perception", "control", "simulation"]


def test_families_pull_in_the_families_they_build_on(rpp_setup, tmp_path):
    config = rpp_setup.Config(script_dir=REPO, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    compose = tmp_path / "compose.yaml"
    compose.write_text("image: rpp-dev:0.1.0\n", encoding="utf-8")
    families = rpp_setup._families_for_compose(config, compose)
    assert set(families) == {"dev", "perception", "control"}
    assert "capture" not in families


def test_prune_checkouts_only_touches_third_party(rpp_setup, tmp_path, monkeypatch):
    rpp_dir = tmp_path / "rpp"
    first_party = rpp_dir / "perception" / "demo_pkg"
    (first_party / ".git").mkdir(parents=True)
    unused_third_party = rpp_dir / "third_party" / "realsense-ros"
    (unused_third_party / ".git").mkdir(parents=True)
    kept_third_party = rpp_dir / "third_party" / "franka-ros2"
    (kept_third_party / ".git").mkdir(parents=True)
    config = rpp_setup.Config(script_dir=tmp_path, devcontainer_dir=tmp_path, rpp_dir=rpp_dir)
    monkeypatch.setattr(rpp_setup, "_checkout_has_local_work", lambda repo: False)

    rpp_setup._prune_checkouts(config, {"third_party/franka-ros2"})

    assert first_party.is_dir()
    assert kept_third_party.is_dir()
    assert not unused_third_party.exists()


def _git_test_env() -> dict[str, str]:
    return {
        "GIT_AUTHOR_NAME": "RPP Test",
        "GIT_AUTHOR_EMAIL": "rpp@example.com",
        "GIT_COMMITTER_NAME": "RPP Test",
        "GIT_COMMITTER_EMAIL": "rpp@example.com",
        "GIT_CONFIG_NOSYSTEM": "1",
        "GIT_CONFIG_GLOBAL": "/dev/null",
        "PATH": "/usr/bin:/bin:/usr/local/bin",
    }


def _run_git(*args: str, env: dict[str, str]) -> None:
    import subprocess

    subprocess.run(["git", *args], check=True, env=env, capture_output=True)


def _init_cloned_repo(tmp_path: Path, name: str, *, detached_tag: bool = False) -> Path:
    env = _git_test_env()
    origin = tmp_path / "remotes" / f"{name}.git"
    origin.parent.mkdir(parents=True, exist_ok=True)
    _run_git("init", "--bare", "-b", "main", str(origin), env=env)

    seed = tmp_path / "seed" / name
    seed.mkdir(parents=True)
    _run_git("init", "-b", "main", str(seed), env=env)
    (seed / "README.md").write_text("base\n", encoding="utf-8")
    _run_git("-C", str(seed), "add", "README.md", env=env)
    _run_git("-C", str(seed), "commit", "-m", "initial", env=env)
    _run_git("-C", str(seed), "remote", "add", "origin", str(origin), env=env)
    _run_git("-C", str(seed), "push", "-u", "origin", "main", env=env)
    if detached_tag:
        _run_git("-C", str(seed), "tag", "v1.0.0", env=env)
        _run_git("-C", str(seed), "push", "origin", "v1.0.0", env=env)

    checkout = tmp_path / "rpp" / "third_party" / name
    checkout.parent.mkdir(parents=True, exist_ok=True)
    _run_git("clone", str(origin), str(checkout), env=env)
    if detached_tag:
        _run_git("-C", str(checkout), "checkout", "--detach", "v1.0.0", env=env)
    return checkout


def test_prune_checkouts_preserves_dirty_unpushed_and_stashed_third_party(rpp_setup, tmp_path):
    import subprocess

    env = _git_test_env()
    clean_repo = _init_cloned_repo(tmp_path, "clean-pkg")
    clean_tag_repo = _init_cloned_repo(tmp_path, "clean-tag-pkg", detached_tag=True)
    modified_repo = _init_cloned_repo(tmp_path, "modified-pkg")
    (modified_repo / "README.md").write_text("edited\n", encoding="utf-8")

    untracked_repo = _init_cloned_repo(tmp_path, "untracked-pkg")
    (untracked_repo / "notes.txt").write_text("local\n", encoding="utf-8")

    unpushed_branch_repo = _init_cloned_repo(tmp_path, "unpushed-branch-pkg")
    (unpushed_branch_repo / "README.md").write_text("commit\n", encoding="utf-8")
    subprocess.run(["git", "-C", str(unpushed_branch_repo), "commit", "-am", "local commit"],
                   check=True, env=env, capture_output=True)

    unpushed_detached_repo = _init_cloned_repo(tmp_path, "unpushed-detached-pkg", detached_tag=True)
    (unpushed_detached_repo / "README.md").write_text("detached\n", encoding="utf-8")
    subprocess.run(["git", "-C", str(unpushed_detached_repo), "commit", "-am", "detached commit"],
                   check=True, env=env, capture_output=True)

    stashed_repo = _init_cloned_repo(tmp_path, "stashed-pkg")
    (stashed_repo / "README.md").write_text("stashed\n", encoding="utf-8")
    subprocess.run(["git", "-C", str(stashed_repo), "stash", "push", "-m", "wip"],
                   check=True, env=env, capture_output=True)

    kept_with_nested = _init_cloned_repo(tmp_path, "kept-pkg")
    nested = kept_with_nested / "sub"
    (nested / ".git").mkdir(parents=True)

    config = rpp_setup.Config(
        script_dir=tmp_path,
        devcontainer_dir=tmp_path,
        rpp_dir=tmp_path / "rpp",
    )
    rpp_setup._prune_checkouts(config, {"third_party/kept-pkg"})

    assert not clean_repo.exists()
    assert not clean_tag_repo.exists()
    assert modified_repo.is_dir()
    assert untracked_repo.is_dir()
    assert unpushed_branch_repo.is_dir()
    assert unpushed_detached_repo.is_dir()
    assert stashed_repo.is_dir()
    assert nested.is_dir()


def test_keep_unused_flag_parses_and_skips_pruning(rpp_setup, tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["rpp_setup.py", "--keep-unused"])
    assert rpp_setup._parse_args().keep_unused is True
    monkeypatch.setattr(sys, "argv", ["rpp_setup.py"])
    assert rpp_setup._parse_args().keep_unused is False

    pruned = []
    monkeypatch.setattr(rpp_setup, "_prune_checkouts", lambda config, keep: pruned.append(keep))
    monkeypatch.setattr(rpp_setup, "_check_prerequisites", lambda: None)
    monkeypatch.setattr(rpp_setup, "_load_accelerator_environment", lambda config: None)
    monkeypatch.setattr(rpp_setup, "_site_import_list",
                        lambda config, site: (tmp_path / "site", tmp_path / "repos.repos"))
    monkeypatch.setattr(rpp_setup, "_import_repositories", lambda *a: None)
    monkeypatch.setattr(rpp_setup, "_pin_existing_repositories", lambda *a: None)
    monkeypatch.setattr(rpp_setup, "_remove_legacy_colcon_defaults", lambda: None)
    monkeypatch.setattr(rpp_setup, "_ignore_shadowing_vendored_packages", lambda config: None)
    monkeypatch.setattr(rpp_setup, "_seed_site", lambda *a: False)
    config = rpp_setup.Config(
        script_dir=tmp_path,
        devcontainer_dir=tmp_path,
        rpp_dir=tmp_path / "rpp",
    )
    monkeypatch.setattr(rpp_setup, "_make_config", lambda: config)

    monkeypatch.setattr(sys, "argv", ["rpp_setup.py", "--keep-unused"])
    rpp_setup.main()
    assert pruned == []

    monkeypatch.setattr(sys, "argv", ["rpp_setup.py"])
    rpp_setup.main()
    assert len(pruned) == 1


def test_run_demo_sets_up_without_starting_services(rpp_setup, tmp_path, monkeypatch, capsys):
    site_dir = tmp_path / "sites" / "sim-manipulation"
    site_dir.mkdir(parents=True)
    (site_dir / "site.yaml").write_text("hardware: simulated\n", encoding="utf-8")
    config = rpp_setup.Config(script_dir=tmp_path, devcontainer_dir=tmp_path, rpp_dir=tmp_path)
    options = rpp_setup.Options(update=False, prebuild=False)

    monkeypatch.setattr(rpp_setup, "_check_demo_prerequisites", lambda: True)
    monkeypatch.setattr(rpp_setup, "_install_site_files", lambda *a: None)
    monkeypatch.setattr(rpp_setup, "_families_for_compose", lambda *a: ["ui"])
    monkeypatch.setattr(rpp_setup, "_ensure_semantic_models", lambda *a: True)

    commands = []

    def fake_run(cmd, cwd=None, capture=False, check=False):
        commands.append(cmd)
        return type("R", (), {"returncode": 0, "stdout": "", "stderr": ""})()

    monkeypatch.setattr(rpp_setup, "_run", fake_run)

    assert rpp_setup._run_demo(config, options, site_dir) is True
    assert not any("--execute" in cmd for cmd in commands)
    assert "./scripts/rpp_demo.py up" in capsys.readouterr().out


def test_demo_prerequisites_do_not_require_nvidia_ctk(rpp_setup, monkeypatch):
    monkeypatch.setattr(rpp_setup.shutil, "which", lambda _cmd: None)
    monkeypatch.setattr(rpp_setup, "_run", lambda *a, **k: type("R", (), {"returncode": 0})())
    monkeypatch.setenv("DISPLAY", ":0")

    assert rpp_setup._check_demo_prerequisites() is True
