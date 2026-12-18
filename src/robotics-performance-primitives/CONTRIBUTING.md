# Contributing to RPP

All first-party Robotics Performance Primitives components live under
`src/robotics-performance-primitives/rpp/<domain>/<component>` in
[`open-edge-platform/robotics-ai-suite`](https://github.com/open-edge-platform/robotics-ai-suite).
Sign every commit with a Developer Certificate of Origin (`git commit -s`) as required by the
parent repository's root `CONTRIBUTING.md`.

## Workflow

| Branch   | Purpose                                    |
| -------- | ------------------------------------------ |
| `main`   | Stable, release-ready code. Protected.     |
| `dev`    | Integration branch for the current sprint. |
| `feat/*` | New features, branched from `dev`.         |
| `fix/*`  | Bug fixes, branched from `dev` or `main`.  |
| `docs/*` | Documentation-only changes.                |

1. Branch from `dev` (or `main` for hotfixes). Direct pushes to `main` are blocked.
2. Follow the [coding guidelines](#coding-guidelines) and [commit format](#commit-messages).
3. Run host checks and package tests before opening a pull request targeting `dev`.
4. After review approval, squash-merge and delete the branch.

### Checks and linting

No GitHub Actions workflows run on pull requests yet. Run workspace checks on the host
and ROS 2 package builds, tests, and ament linters inside the dev container:

```bash
# On the host, from the repository root
python3 -m pytest deployment/tests -q

# Inside the dev container
cd ~/rpp-ws
colcon build --packages-select <your-package>
colcon test --packages-select <your-package> --event-handlers console_cohesion+
colcon test-result --verbose
```

ROS 2 ament linters run as part of `colcon test`:

| Linter               | Scope  | Checks                                                               |
| -------------------- | ------ | -------------------------------------------------------------------- |
| `ament_flake8`       | Python | PEP 8 (`--linelength 100` for the 100-char limit; default is 99)     |
| `ament_pep257`       | Python | Docstring conventions                                                |
| `ament_xmllint`      | XML    | Valid `package.xml` and launch XML                                   |
| `ament_lint_cmake`   | CMake  | `CMakeLists.txt` style                                               |
| `ament_clang_format` | C++    | `clang-format` compliance                                            |

No linter checks the 80-character limit for comments and docstrings.

### Clean-clone validation

Before merging a release branch, validate it from a fresh clone:

```bash
scripts/rpp_clean_validate.sh --branch main
```

This clones the branch into `.tmp/clean-validate/`, runs
`scripts/rpp_setup.py --site sim-dev --prebuild --no-cache`, and runs `colcon build`
and `colcon test` inside the container, skipping lint tests. Pass `--skip-image` to
reuse an existing image.

## Commit messages

Use `<type>(<scope>): <short summary>` with a summary under 72 characters:

- **Types.** `feat`, `fix`, `docs`, `refactor`, `test`, `ci`, `chore`.
- **Scope.** Package, component, or area name, such as `fix(tf-utils): handle near-zero quaternion norm`.

## Adding components and dependencies

### First-party component

1. Open an issue describing the component, its domain (`experience`, `infra`, `motion`,
   `perception`, or `robot-descriptions`), and its dependencies.
2. Add the package under `rpp/<domain>/<component>/` with `README.md`, `LICENSE`,
   `DEPENDENCIES.md`, and SPDX headers.
3. If an image family builds from the component, register it under `sources` and
   `families` in [deployment/runtime.sources.yaml](deployment/runtime.sources.yaml)
   (`directory: rpp/<domain>/<component>` and optional `files:` relative to `directory`).
4. Update [.github/CODEOWNERS](.github/CODEOWNERS) and verify the manifest:

   ```bash
   python3 -m pytest deployment/tests/test_source_manifest.py
   ```

### External third-party dependency

1. Add the repository under `repositories` in
   [deployment/runtime.sources.yaml](deployment/runtime.sources.yaml) with
   `path: rpp/third_party/<name>`, an HTTPS `url`, and a pinned 40-character commit SHA.
2. Verify the manifest and generated import list:

   ```bash
   python3 -m deployment.render.repo_manifests
   python3 -m pytest deployment/tests/test_source_manifest.py
   ```

## Coding guidelines

### Python

- Follow PEP 8 with 100-character code lines and 80-character comments and docstrings.
- Add type hints to all function signatures and Google-style docstrings to public
  classes and functions.
- Use `pathlib.Path` instead of `os.path` for file system operations.
- Check the standard library and existing dependencies before writing a helper; place
  shared helpers in a utilities module.

### C++

- Follow the ROS 2 C++ style guide (Google C++ Style) and format with `clang-format`
  using the package `.clang-format` or the workspace default.
- Use `ament_cmake` for all C++ packages.
- Use `snake_case` for functions and variables, `CamelCase` for classes, and smart
  pointers over raw pointers.
- Log with `RCLCPP_INFO`, `RCLCPP_WARN`, and `RCLCPP_ERROR` instead of `std::cout`.

### ROS and robotics

- Prefer existing ROS packages, messages, and services. Place custom messages and
  services in separate packages so other packages can reuse them.
- Follow ROS naming conventions for packages, nodes, topics, services, and parameters,
  and declare and validate parameters explicitly.
- Log with `RCLCPP_INFO` in C++ and `rclpy.logging` in Python.
- Give every runtime package a `README.md` stating its purpose, usage, nodes, inputs, outputs,
  and parameters, and provide include-ready launch files. Thin sibling `*_msgs` and
  `*_moveit_config` packages may rely on their parent component's `README.md`.
- Rate-limit publishers and subscribers, and pause publishers when they have no active
  subscribers.
- Use SI units (make exceptions only where precision requires another unit, such as
  millimeters), follow ROS REP 103, 105, and 120 for frame names and orientation, and
  use monogram notation for frames in code.

### Markdown

- Use sentence-case headings, aligned `|` tables for structured data, and fenced code
  blocks with a language tag.

### Licensing and third-party assets

- Start every source file with a two-line SPDX header (`Apache-2.0`) as its first
  comment, using the year of first publication, such as `2026` or `2025`:

  ```python
  # Copyright (c) 2026 Intel Corporation
  # SPDX-License-Identifier: Apache-2.0
  ```

- Every package and repository uses the Apache License, Version 2.0 ([LICENSE](LICENSE)).
- Every third-party asset (mesh, URDF, model weight, texture, or dataset) committed in
  the repository must:
  1. Keep its upstream license file in the same directory, such as `meshes/LICENSE.txt`.
  2. Be listed in [NOTICE](NOTICE) with asset name, source URL, copyright holder, and
     SPDX identifier.
  3. Retain its original license. Never relicense third-party assets to Apache-2.0.
- Do not add assets with unknown provenance to a release branch.

## License

Contributions are licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE).
