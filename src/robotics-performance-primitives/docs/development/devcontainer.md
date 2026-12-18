# Dev container

Use the dev container for day-to-day editing, debugging, and full workspace builds in VS Code.
For agentic coding workflows, the dev container gives coding agents a consistent environment with
all required dependencies pre-installed so they run tasks and simulations in the right container.

## Prerequisites

Install these tools on your host before you start:

- Git and Git LFS. Run `git lfs install` once per user.
- Docker Engine. See the [Docker Engine install guide](https://docs.docker.com/engine/install/ubuntu/).
- VS Code with the Dev Containers extension. Download [VS Code](https://code.visualstudio.com/),
  then run `code --install-extension ms-vscode-remote.remote-containers`.
- `vcstool`. Install it with `sudo apt install python3-vcstool` or `pip install vcstool`.

## 1. Clone and bootstrap

This guide uses the `sim-dev` site (`sites/sim-dev/site.yaml`), which needs no cameras, robot,
GPU, or GUI settings.
The dev container renderer reads the `development`, `ros`, and `user` sections of the site file
and writes `.devcontainer/rpp-sim-dev/devcontainer.json` (git-ignored).
For how sites work and how to configure a robot site, see
[install and configure a site](../deployment/new-site.md).

Clone only RPP from `robotics-ai-suite` using a partial sparse checkout, import external
third-party dependencies, and render the dev container:

```bash
git lfs install
git clone --filter=blob:none --sparse https://github.com/open-edge-platform/robotics-ai-suite.git ~/robotics-ai-suite
cd ~/robotics-ai-suite
git sparse-checkout set src/robotics-performance-primitives
cd src/robotics-performance-primitives
./scripts/rpp_setup.py --site sim-dev
```

Pass `--prebuild` to build `rpp-dev:0.1.0` after rendering (once the base image families below
exist).
Do not edit files under `.devcontainer/` by hand because `rpp_setup.py` and the renderer overwrite
them.

<details>
<summary>Manual rendering, third-party updates, and rpp_setup.py options</summary>

To copy the site template and render `.devcontainer/rpp-sim-dev/devcontainer.json` manually:

```bash
mkdir -p sites/sim-dev
cp deployment/config/site.sim-dev.example.yaml sites/sim-dev/site.yaml
python3 -m deployment.render.devcontainer --site sites/sim-dev/site.yaml --output-root .
```

Re-run `python3 -m deployment.render.devcontainer --site sites/sim-dev/site.yaml --output-root .`
after every edit to `sites/sim-dev/site.yaml`.

To update external third-party checkouts under `rpp/third_party/`, run `./scripts/rpp_setup.py --update`.
First-party components live in this repository and update with `git pull`.

| Option       | Effect                                                                          |
| ------------ | ------------------------------------------------------------------------------- |
| `--update`   | Update downloaded third-party repositories from origin with `vcs`               |
| `--prebuild` | Build `rpp-dev:0.1.0` after repository setup (requires the base families below) |
| `--no-cache` | With `--prebuild`, build the image without the Docker layer cache               |

</details>

## 2. Build the developer image

The developer image (`dev` family in [runtime.sources.yaml](../../deployment/runtime.sources.yaml))
depends on two base runtime families: `perception` (OpenVINO, Intel GPU and NPU user space, and
perception packages in `/opt/rpp`) and `control` (`libfranka` in `/opt/franka`).

Build all three families once from the repository root:

```bash
python3 -m deployment.build.build_runtime --family perception
python3 -m deployment.build.build_runtime --family control
python3 -m deployment.build.build_runtime --family dev \
  --build-arg USERNAME="$USER" --build-arg USER_UID="$(id -u)"
```

VS Code builds the same `dev` image on first reopen and stops with the build command if a base
family is missing.
Rebuild a family after its source pins change.

<details>
<summary>What the developer image includes and excludes</summary>

The developer image includes development tools (`git`, `vim`, `tmux`, `terminator`, `zsh`, `colcon`,
`rosdep`, `vcstool`, `flake8`, and `pytest` plugins), a non-root user matching your host UID, and
`sudo`.

It excludes three items that belong to the site or workspace:

- **YOLO26 semantic models.** Generate them per site with
  `deployment/scripts/generate_semantic_models.sh --output sites/<site>/models/semantic`.
  See the [simulated demo guide](../testing/simulated-demo.md) for license terms.
- **Third-party Franka ROS packages.** The workspace builds `franka_hardware` and companion packages
  from `rpp/third_party/franka-ros2` against `libfranka` in the image.
- **System and ROS packages managed by `rosdep`.** Run `rpp-deps` inside the container to install
  them.

</details>

## 3. Open the dev container (skip for agentic setups)

Open the repository in VS Code:

```bash
code .
```

Run **Dev Containers: Reopen in Container** from the command palette (`Ctrl+Shift+P`).
If VS Code prompts for a configuration, select `rpp-sim-dev`.

Inside the container, the workspace opens at `~/rpp-ws/src`.
See [workspace layout and component catalog](workspace-layout.md#inside-the-dev-container) for the
directory structure.

## 4. Build the workspace

Install workspace dependencies and build all packages in Release mode with the container helper
commands:

```bash
rpp-deps      # run rosdep for the whole workspace
rpp-build     # build all packages in Release mode and source the overlay on success
```

Pass `colcon` arguments to narrow a build, such as `rpp-build --packages-up-to physics_sim`.
The `build`, `install`, and `log` directories live on named Docker volumes so a container rebuild
keeps them.
To clear those directories, run `rpp-clean` instead of `rm -rf`.
If `rpp-deps` cannot find an APT package, run `sudo apt-get update` first.

<details>
<summary>How the workspace helpers work</summary>

- Both helpers read `RPP_WORKSPACE`, which the dev container sets to the mounted checkout, so they
  work with both standard and Docker-socket layouts.
- `rpp-build` builds every package in the repository with no skips and without
  `--continue-on-error`.
- `rpp-deps` skips `libfranka` (pre-installed in `/opt/franka`), `ament_python`, and
  `python3-pybullet` (installed with `pip`), matching the host installer.
- Every new container terminal sources the workspace overlay automatically through `~/.bashrc`.

</details>

## 5. Run services from the terminal

You can run the same services that Docker Compose runs directly from terminals inside the dev
container against your workspace build. Use Docker Compose for full demos, agentic setups, and 
deployments where each service runs in its own image.

Run `rpp-build` first, then render the site inside the container so bind-mount paths match the
container filesystem:

```bash
cd ~/rpp-ws/src
python3 -m deployment.render.compose --config sites/sim-manipulation/site.yaml \
  --output sites/sim-manipulation/rendered --profile full
```

Start, inspect, and stop services with `rpp-services` (set `RPP_SITE` to target a different site):

```bash
rpp-services list                           # list the site's services and status
rpp-services start --with-deps sim-scene    # start a service and its dependencies
rpp-services logs sim-scene --lines 60      # show the last 60 log lines
rpp-services stop sim-scene                 # stop the service process group
rpp-services stop --all                     # stop all running services
```

Each service runs in its own process group and writes logs to `/tmp/rpp-dev-services/logs/` (pass
`--state-dir DIR` to change that path).
If a service needs an executable from another runtime image, `rpp-services` refuses to start it and
prints the reason.

## Configure the dev container in the site file

Edit `sites/sim-dev/site.yaml` to customize the dev container, then re-run
`python3 -m deployment.render.devcontainer --site sites/sim-dev/site.yaml --output-root .` and
reopen the container in VS Code.
The dev container renderer uses only the `development`, `ros`, and `user` sections (plus `gui` and
`services.<name>.groups` when set) and ignores the release deployment sections.

Use `ros.discovery_range: SUBNET` with care.
A dev container on a shared domain can subscribe to and publish on live robot topics.
Switch back to `LOCALHOST` when you do not need network discovery.

<details>
<summary>Site file settings for the dev container</summary>

| Setting                     | Default in `sim-dev`                     | Effect                                                                                                                                                                                                                 |
| --------------------------- | ---------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ros.domain_id`             | `141`                                    | ROS 2 domain ID used in every container shell                                                                                                                                                                          |
| `ros.discovery_range`       | `LOCALHOST`                              | `LOCALHOST` isolates traffic to this host. `SUBNET` enables discovery of other ROS 2 nodes on your network and prints a warning during rendering.                                                                      |
| `user.uid`                  | `1000`                                   | Container user ID. Must equal your host UID (`id -u`).                                                                                                                                                                 |
| `development.image`         | `rpp-dev:0.1.0`                          | Image tag used for the build and layer cache. Keep the default unless you manage custom tags.                                                                                                                          |
| `development.dotfiles`      | `[]`                                     | Dotfiles from `$HOME` to mount into the container, such as `.vimrc`                                                                                                                                                    |
| `development.docker_socket` | `false`                                  | Mounts the host Docker socket so the container can run `docker compose`. Mounting the socket grants host-root access, so enable it only on hosts you control. When enabled, the workspace mounts at its host path.      |
| `gui.xauthority`            | not set                                  | Mounts an Xauthority file when your X server requires one                                                                                                                                                              |
| `ros.dds_config`            | `../../deployment/config/cyclonedds.xml` | Mounts a CycloneDDS XML file. The default allows only loopback. Delete this line when using `SUBNET` discovery.                                                                                                        |
| `services.<name>.groups`    | not set                                  | Adds numeric host groups, such as the `render` group for `/dev/dri`                                                                                                                                                    |

</details>

## Related guides

- [Developer guide](README.md). Choose a workspace setup and development workflow.
- [ROS workspace](ros-workspace.md). Build RPP directly on Ubuntu 24.04 with ROS 2 Jazzy without a
  container.
- [Workspace layout and component catalog](workspace-layout.md). Browse repository domains,
  packages, and the third-party manifest.
- [Install and configure a site](../deployment/new-site.md). Configure a site for a physical robot
  or custom host.
