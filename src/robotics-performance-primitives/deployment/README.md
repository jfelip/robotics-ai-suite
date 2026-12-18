# Deployment tooling

This directory renders, checks, builds, and starts the containerized RPP deployment.

## Where to start

| Goal                                                                                      | Guide                                                                        |
| ----------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------- |
| Real-hardware bring-up and cutover                                                        | [Real-hardware bring-up and cutover](../docs/deployment/real-hardware.md)    |
| Create a site (renders Docker Compose services for perception, action, and visualization) | [Install and configure a site](../docs/deployment/new-site.md)               |
| Bring up a new host from copied images                                                    | [New host bring-up](../docs/deployment/new-host-bringup.md)                  |
| Prepare offline acceptance                                                                | [Pre-cutover acceptance](../docs/deployment/pre-cutover.md)                  |
| Look up a command, gate, or probe                                                         | [CLI and runtime reference](../docs/deployment/cli-and-runtime-reference.md) |

## Directory layout

- `render/`: renders a site file into a Compose bundle, camera configuration, dev
  container, repository manifests, and RViz layout.
- `operate/`: staged bring-up, recovery, preflight, and runtime checks.
- `build/`: runtime and developer image family builds.
- `qualify/`: acceptance, GPU, and model checks. `qualify/probes/` and
  `qualify/camera_fixture/` are mounted into containers during tests.
- `release/`: acceptance gates and release-bundle verification.
- `images/`, `config/`, `schema/`: Dockerfiles, site templates, and schemas.
- `tests/`: unit tests. Run them with `python3 -m pytest deployment/tests`.

## Accelerator devices

Each site declares its Intel accelerators in the `accelerators` section of
`site.yaml`. That section holds all host device paths and group IDs in one place. A
service that uses an accelerator names it, such as `accelerators: [gpu]`, to add the
device node and group. Other device nodes such as `/dev/dma_heap/system` remain in
the service's `devices` list with their own `groups`.

| Key                        | Meaning                                                                                                                        |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| `gpu.device`, `npu.device` | Host device node, for example `/dev/dri/renderD128` or `/dev/accel/accel0`                                                     |
| `group`                    | Numeric group ID that owns the node on this host. Retrieve it with `stat -c %g <device>`                                       |
| `required`                 | `true` blocks cutover in preflight if the node is missing; `false` treats it as optional. Defaults are `gpu: true`, `npu: false` |

`python3 -m deployment.operate.preflight --compose <rendered>/compose.yaml`
verifies four accelerator conditions:

- Each required device node exists on the host.
- Its owning group matches `group`.
- For a required NPU, the `intel_vpu` kernel module is loaded
  (`lsmod | grep intel_vpu`).
- Every service mounting the node lists `group`. Preflight also checks services
  that list a device node directly under `devices`.

The host supplies only the kernel side: the GPU node (`i915` or `xe`) and, for an
NPU, the `intel_vpu` module and `/dev/accel`. Inside the images, Intel GPU
user-space drivers (Level Zero, OpenCL, VA-API, and oneVPL) are installed through
APT from Intel's official `ppa:kobuk-team/intel-graphics` repository with a pinned
GPG key fingerprint, and the Intel NPU driver (`v1.33.0`) is fetched from official
GitHub Releases and verified by pinned SHA-256 inside
`images/perception.Dockerfile`. Containers do not use host user-space libraries,
so host library updates do not alter them. Only the host kernel driver must remain
compatible with container user space; the tested kernel range is not yet recorded.
