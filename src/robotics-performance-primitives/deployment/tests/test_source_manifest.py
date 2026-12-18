# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

import pytest
import yaml

from deployment.render.camera_config import ConfigurationError
from deployment.render.repo_manifests import main as generate
from deployment.render.source_manifest import is_revision, load_manifest, resolve_revision

MANIFEST = Path(__file__).resolve().parents[1] / "runtime.sources.yaml"


def test_checked_in_manifest_is_valid_and_resolves_every_source():
    manifest = load_manifest(MANIFEST)
    sources = manifest.sources()
    assert sources and "vla" in sources and "camera_capture" in sources
    assert "realsense" not in sources
    assert sources["vla"]["files"] == ["rpp/motion/fr3-vla/src/franka_fr3_arm_controllers"]
    assert sources["camera_shm"]["directory"] == "rpp/infra/camera-shm"
    assert sources["camera_shm"]["files"] == ["rpp/infra/camera-shm"]
    assert sources["render_publisher"]["directory"] == "rpp/experience/render-publisher"
    assert sources["render_publisher"]["files"] == ["rpp/experience/render-publisher"]
    assert sources["franka_ros"]["directory"] == "."
    assert "franka_hardware" in sources["franka_ros"]["files"]
    for name, spec in sources.items():
        assert is_revision(spec["revision"])
        assert spec["path"].is_absolute() and manifest.root in spec["path"].parents or spec["path"] == manifest.root
        if spec["path"] == manifest.root:
            assert manifest.source_dir(name).is_dir()


def test_repo_manifests_emits_third_party_import_list(tmp_path, capsys):
    assert generate([]) == 0
    stdout_entries = yaml.safe_load(capsys.readouterr().out)["repositories"]
    out_file = tmp_path / "third_party.repos"
    assert generate(["--output", str(out_file)]) == 0
    file_entries = yaml.safe_load(out_file.read_text(encoding="utf-8"))["repositories"]
    assert stdout_entries == file_entries
    assert all(key.startswith("third_party/") for key in stdout_entries)


def test_repos_directory_is_removed():
    assert not (MANIFEST.parents[1] / "repos").exists()


def _write(tmp_path, data):
    path = tmp_path / "runtime.sources.yaml"
    path.write_text(yaml.safe_dump(data))
    return path


def _minimal():
    return yaml.safe_load(MANIFEST.read_text())


@pytest.mark.parametrize("edit", [
    lambda m: m["repositories"]["franka-ros2"].update(revision="../escape"),
    lambda m: m["repositories"]["franka-ros2"].update(group="private"),
    lambda m: m["repositories"]["franka-ros2"].update(url="http://example.invalid/repo"),
    lambda m: m["repositories"]["franka-ros2"].update(path="/absolute/repo"),
    lambda m: m["sources"]["perception"].update(repository="missing"),
    lambda m: m["sources"]["perception"].pop("directory"),
    lambda m: m["sources"]["perception"].update(files=[]),
    lambda m: m["sources"]["perception"].update(files=["../escape"]),
    lambda m: m.update(schema_version=2),
])
def test_invalid_manifest_is_rejected(tmp_path, edit):
    data = _minimal()
    edit(data)
    with pytest.raises(ConfigurationError):
        load_manifest(_write(tmp_path, data))


def test_released_lists_are_exactly_the_external_repositories_the_image_families_use():
    from deployment.render.repo_manifests import module_repositories, render

    manifest = load_manifest(MANIFEST)
    used_external = module_repositories(manifest)
    third_party = yaml.safe_load(render(manifest))["repositories"]
    listed = {entry["url"] for entry in third_party.values()}
    assert listed == {manifest.repository(name)["url"] for name in used_external}
    assert all(key.startswith("third_party/") for key in third_party)


def test_branch_names_and_full_shas_are_valid_pins():
    assert is_revision("rpp-0.1-rc") and is_revision("feature/x_1.2")
    assert is_revision("a" * 40)
    for bad in ("", "-rc", "../x", "a..b", "x.lock", "trailing/", "two//slashes", "has space"):
        assert not is_revision(bad), bad


def test_manifest_accepts_a_branch_pin(tmp_path):
    path = _write(tmp_path, {
        "schema_version": 1, "root": ".",
        "repositories": {"repo": {"path": "rpp/third_party/repo",
                                  "url": "https://example.invalid/repo.git",
                                  "revision": "rpp-0.1-rc"}},
        "sources": {}, "families": {},
    })
    assert load_manifest(path).repository("repo")["revision"] == "rpp-0.1-rc"


def _git(repo, *args):
    import subprocess
    return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()


def test_resolve_revision_prefers_origin_branch_head(tmp_path):
    import subprocess
    origin = tmp_path / "origin"
    origin.mkdir()
    subprocess.run(["git", "init", "-q", "-b", "rpp-0.1-rc", str(origin)], check=True)
    _git(origin, "config", "user.email", "t@example.invalid")
    _git(origin, "config", "user.name", "t")
    (origin / "a").write_text("1")
    _git(origin, "add", "a")
    _git(origin, "commit", "-q", "-m", "one")
    first = _git(origin, "rev-parse", "HEAD")
    clone = tmp_path / "clone"
    subprocess.run(["git", "clone", "-q", str(origin), str(clone)], check=True)
    (origin / "a").write_text("2")
    _git(origin, "commit", "-q", "-am", "two")
    second = _git(origin, "rev-parse", "HEAD")
    _git(clone, "fetch", "-q", "origin")

    assert resolve_revision(clone, "rpp-0.1-rc") == second
    assert resolve_revision(clone, "HEAD") == first
    assert resolve_revision(clone, first) == first
    with pytest.raises(ConfigurationError):
        resolve_revision(clone, "no-such-branch")
    with pytest.raises(ConfigurationError):
        resolve_revision(clone, "0" * 40)


def test_export_source_handles_monorepo_subdirectory_and_lfs(tmp_path):
    from deployment.build.build_runtime import export_source

    manifest = load_manifest(MANIFEST)
    spec = manifest.sources()["robot"]
    commit = resolve_revision(spec["path"], spec["revision"])
    context = export_source(spec["path"], {**spec, "revision": commit}, tmp_path / "robot")
    assert (context / "panda_umi_demo.rviz").is_file()
    assert (context / "panda_umi_description" / "package.xml").is_file()
    # Verify an LFS-tracked mesh inside the exported subdirectory was materialized (not a pointer).
    mesh = context / "panda_umi_description" / "meshes" / "panda" / "link0.obj"
    assert mesh.is_file() and not mesh.read_bytes().startswith(b"version https://git-lfs.github.com/spec/v1\n")

    # Verify whole-directory export (omitted `files:` in the manifest) produces the full package tree.
    shm_spec = manifest.sources()["camera_shm"]
    shm_context = export_source(shm_spec["path"], {**shm_spec, "revision": commit}, tmp_path / "shm")
    assert (shm_context / "rpp_camera_msgs" / "package.xml").is_file()
    assert (shm_context / "rpp_camera_shm" / "package.xml").is_file()


def test_pi05_family_exports_runtime_and_locked_requirements(tmp_path):
    from deployment.build.build_runtime import export_source

    manifest = load_manifest(MANIFEST)
    family = manifest.data["families"]["pi05"]
    assert family["images"]["base"] == "perception"
    assert "vla_runtime" in family["sources"]
    spec = manifest.sources()["vla_runtime"]
    commit = resolve_revision(spec["path"], spec["revision"])
    context = export_source(spec["path"], {**spec, "revision": commit}, tmp_path / "vla")
    assert (context / "src/fr3_vla/package.xml").is_file()
    assert (context / "requirements-pi05.lock").is_file()


def test_export_source_and_seed_files_work_when_nested_in_parent_repo(tmp_path):
    import hashlib
    import subprocess
    from deployment.build.build_runtime import export_source
    from deployment.render.prepare_site import FILES, WORKSPACE_FILES, seed_files

    parent = tmp_path / "suite"
    rpp_root = parent / "src" / "robotics-performance-primitives"
    pkg_dir = rpp_root / "rpp" / "motion" / "action_chunk_execution"
    cfg_dir = pkg_dir / "action_chunk_executor" / "config"
    cfg_dir.mkdir(parents=True)
    (cfg_dir / "action_chunk_executor.yaml").write_text("executor: ok\n")
    payload = b"binary-mesh-payload\n"
    digest = hashlib.sha256(payload).hexdigest()
    pointer = f"version https://git-lfs.github.com/spec/v1\noid sha256:{digest}\nsize {len(payload)}\n"
    (pkg_dir / "mesh.obj").write_text(pointer)
    subprocess.run(["git", "init", "-q", str(parent)], check=True)
    subprocess.run(["git", "-C", str(parent), "config", "user.email", "t@example.invalid"], check=True)
    subprocess.run(["git", "-C", str(parent), "config", "user.name", "t"], check=True)
    subprocess.run(["git", "-C", str(parent), "add", "."], check=True)
    subprocess.run(["git", "-C", str(parent), "commit", "-q", "-m", "init"], check=True)
    # Place the real LFS object in the parent repository's .git/lfs/objects store only.
    lfs_obj = parent / ".git" / "lfs" / "objects" / digest[:2] / digest[2:4] / digest
    lfs_obj.parent.mkdir(parents=True)
    lfs_obj.write_bytes(payload)

    commit = resolve_revision(rpp_root, "HEAD")
    spec = {
        "revision": commit,
        "directory": "rpp/motion/action_chunk_execution",
        "files": ["rpp/motion/action_chunk_execution"],
        "path": rpp_root,
    }
    exported = export_source(rpp_root, spec, tmp_path / "out")
    assert (exported / "mesh.obj").read_bytes() == payload

    all_names = {name for name, _ in (*FILES.values(), *WORKSPACE_FILES.values())}
    sources = {name: {"path": tmp_path / "missing", "directory": ".", "revision": "HEAD"}
               for name in all_names}
    sources["executor"] = spec
    contents, _ = seed_files(sources, rpp_root / "deployment")
    assert contents["nodes/action-executor.yaml"] == "executor: ok\n"


def test_ignore_unused_third_party_packages_marks_only_undeclared_subpackages(tmp_path):
    import subprocess
    from deployment.render.repo_manifests import ignore_unused_third_party_packages

    # Multi-package repo (like franka-ros2): only used_pkg is declared in files:.
    multi = tmp_path / "rpp" / "third_party" / "multi"
    for rel in ("used_pkg", "unused_pkg", "nested_unused/sub_pkg", "docs"):
        (multi / rel).mkdir(parents=True)
    (multi / "used_pkg" / "package.xml").write_text("<package/>")
    (multi / "unused_pkg" / "package.xml").write_text("<package/>")
    (multi / "nested_unused" / "sub_pkg" / "package.xml").write_text("<package/>")
    subprocess.run(["git", "init", "-q", str(multi)], check=True)
    subprocess.run(["git", "-C", str(multi), "config", "user.email", "t@example.invalid"], check=True)
    subprocess.run(["git", "-C", str(multi), "config", "user.name", "t"], check=True)
    subprocess.run(["git", "-C", str(multi), "add", "."], check=True)
    subprocess.run(["git", "-C", str(multi), "commit", "-q", "-m", "init"], check=True)

    # Single-package repo (like franka_description): root package.xml stays untouched.
    single = tmp_path / "rpp" / "third_party" / "single"
    (single / "sub").mkdir(parents=True)
    (single / "package.xml").write_text("<package/>")

    manifest_path = _write(tmp_path, {
        "schema_version": 1, "root": ".",
        "repositories": {
            "multi": {"path": "rpp/third_party/multi",
                      "url": "https://example.invalid/multi.git", "revision": "a" * 40},
            "single": {"path": "rpp/third_party/single",
                       "url": "https://example.invalid/single.git", "revision": "b" * 40},
        },
        "sources": {
            "multi_src": {"repository": "multi", "files": ["used_pkg", "LICENSE"]},
            "single_src": {"repository": "single", "files": ["package.xml", "CMakeLists.txt"]},
        },
        "families": {},
    })

    ignored = ignore_unused_third_party_packages(load_manifest(manifest_path))
    assert ignored == [
        Path("rpp/third_party/multi/nested_unused"),
        Path("rpp/third_party/multi/unused_pkg"),
    ]
    assert not (multi / "used_pkg" / "COLCON_IGNORE").exists()
    assert not (multi / "docs" / "COLCON_IGNORE").exists()
    assert (multi / "unused_pkg" / "COLCON_IGNORE").is_file()
    assert (multi / "nested_unused" / "COLCON_IGNORE").is_file()
    assert not (single / "COLCON_IGNORE").exists()
    # Checkout stays git-clean because COLCON_IGNORE markers are added to .git/info/exclude.
    assert _git(multi, "status", "--porcelain") == ""
