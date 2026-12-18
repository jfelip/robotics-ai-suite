# Pre-cutover acceptance and release packaging

Use this guide to run offline automated acceptance checks and freeze a verified **Release Bundle**
before a supervised physical robot **Cutover**.
For lab bring-up on a dedicated cell, this step is optional.

## Scope and safety boundary

Offline acceptance runs before you connect or touch a physical robot.
Nothing in this workflow stops a running robot stack, rebinds camera devices, changes CPU or kernel
settings, publishes to a live robot ROS domain, starts hardware recovery, or authorizes motion.

Passing offline checks verifies container contracts and fault paths only.
Offline tests do not use physical FR3 geometry and do not qualify live timing, payload retention,
hardware recovery, or physical collision avoidance.

## Step 1. Run offline acceptance checks

Run the acceptance runner on a non-root Linux build host that has Docker, Docker Compose, Python 3
(`pytest`, `PyYAML`, `jsonschema`), and the six built real-hardware **Image Families** (`capture`,
`control`, `calibration`, `perception`, `orchestration`, and `ui`).
Every ROS 2 and C++ test runs inside its candidate container image with no hardware devices on
private Docker networks and isolated ROS domains.

Choose a new output directory and run:

```bash
python3 -m deployment.release.acceptance \
  --output /path/to/new-acceptance-directory
```

The runner writes `acceptance.json`, JUnit XML files, and per-suite logs.
It fails immediately on any failed or empty suite, refuses to convert unavailable tests into passes,
and verifies that image IDs did not change during the run.

<details>
<summary>Suites and evidence covered by deployment.release.acceptance</summary>

- **Deployment tooling (`deployment`).** Unit tests under `deployment/tests`.
- **Control, orchestration, and launch (`modes`, `executor`, `robot-launch`, `camera-capture`).**
  Fault and launch suites inside `rpp-orchestration`, `rpp-control`, and `rpp-capture` covering
  passive startup, competing requests, backend failures, timeouts, stale inputs, cancellation, and
  no automatic rearm.
- **Online calibration (`calibration`).** Runtime and persistence tests inside `rpp-calibration`
  covering per-camera acceptance, tag loss, `set_enabled`, recalibration after camera movement,
  stale streams, and restored calibrations after restart.
- **Queue and geometry mask (`queue`, `geometry-mask`).** C++ GoogleTest suites compiled and run
  inside `rpp-perception` covering the bounded camera queue and `rpp_robot_geometry_mask`
  conversion and collision models.
- **Compose smoke (`compose`).** Isolated Compose bring-up with fake hardware and a passive verifier
  against a freshly seeded site bundle.
- **Synthetic multi-camera integration (`camera`, `calibration-mask`).** Shared-memory `memfd` and
  `SCM_RIGHTS` transport checks (exact pixels, timestamps, restarts, malformed metadata, stale
  sources), plus AprilTag calibration, articulated robot masking, and multi-view TSDF and ESDF
  fusion with synthetic cameras.

</details>


## Step 2. Freeze and verify a Release Bundle

Package the passing acceptance report, source manifest, deployment tooling, site templates, and
archived container images into one checksum-covered **Release Bundle**:

```bash
python3 -m deployment.release.release_bundle \
  --acceptance /path/to/new-acceptance-directory/acceptance.json \
  --gpu-evidence /path/to/gpu-tests/report.json \
  --accept-bounded-gpu-with-waivers \
  --output /path/to/new-candidate --archive-images

cd /path/to/new-candidate
sha256sum -c SHA256SUMS
python3 -m deployment.release.verify_bundle --bundle /path/to/new-candidate
```

- Pass `--gpu-evidence` only when the GPU report matches the exact `rpp-perception` image ID in the
  candidate.
  If you rebuild an image, re-run Step 1 and Step 2 because older evidence cannot authorize a new
  image.
- Pass `--accept-bounded-gpu-with-waivers` with matching GPU evidence to record the accepted
  qualification scope and waived gates.
  Omitting the flag keeps `model-only` status.
- Pass `--archive-images` to save the tested Docker images into the bundle for host transfer and
  rollback.

<details>
<summary>What a Release Bundle contains and how verify_bundle --load-images works</summary>

A Release Bundle includes:

- `manifest.json` recording immutable local image IDs, registry digests when present, source
  revisions, SPDX 2.3 OS package inventories, Python package inventories, and acceptance evidence.
  SPDX entries mark unassessed OS licenses as `NOASSERTION` and are neither legal approvals nor
  vulnerability scans.
- `tooling/deployment/` (without bytecode caches), `tooling/docs/`, `runtime.sources.yaml`,
  `site-template/config/`, generated camera templates, and `config/site.frozen.example.yaml` pinned
  to immutable image IDs.
- Model weights, display credentials, and registry secrets are excluded from the archive.
  Their hashes and required host paths remain explicit in the bundle metadata.

On the target robot host, `python3 -m deployment.release.verify_bundle --bundle PATH --load-images`
verifies `SHA256SUMS`, loads the archived images, and confirms every restored image ID without
starting containers.
Because loading can update local image tags, run `--load-images` only on the intended host or during
an approved rollback.
Frozen image archives prevent dependency drift across hosts and rollbacks.

</details>

## Step 4. Complete operator sign-off before cutover

Before scheduling supervised **Cutover** on the physical robot, complete these human and site gates:

1. Review and approve the candidate image IDs, model hashes, configuration hashes, and GPU
   qualification scope.
2. Verify license notices and redistribution terms, including AGPL-3.0 terms for YOLO26 models.
3. Confirm host device paths, numeric GIDs, NIC and DDS settings, display access, and measured
   calibration geometry for the target cell.
   Do not assume example camera serials or CPU masks match another workstation.
4. Define real-time budgets, supervised test area boundaries, and payload limits.
5. Preserve a complete rollback set (previous images, configuration, models, and calibration files
   as one unit).

When all five gates are approved, execute the supervised handover, disarmed readiness checks,
bounded motion test, and rollback procedure in
[real-hardware bring-up and cutover](real-hardware.md).
