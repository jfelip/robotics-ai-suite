# `tsdf_esdf_cpu`

Standalone, ROS-free C++11 CPU library for multi-camera Truncated Signed Distance Field (TSDF)
integration, Euclidean Signed Distance Field (ESDF) computation, trilinear distance/gradient queries,
and Marching Cubes surface extraction.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Libraries and exported CMake targets

Installing `tsdf_esdf_cpu` exports `tsdf_esdf_cpuConfig.cmake` with the following `tsdf_esdf::`
targets:

| Target                      | Responsibility                                                             |
| --------------------------- | -------------------------------------------------------------------------- |
| `tsdf_esdf::tsdf_esdf_core` | Grid geometry, transforms, camera models, depth views, volumes, flags      |
| `tsdf_esdf::tsdf_esdf_tsdf` | Reference, cached, and SIMD TSDF integrators; multiview fusion; robot mask |
| `tsdf_esdf::tsdf_esdf_esdf` | Wavefront and Euclidean ESDF calculators; lock-free immutable ESDF queries |
| `tsdf_esdf::tsdf_esdf_surface` | Marching Cubes surface extraction and marker geometry helpers           |
| `tsdf_esdf::tsdf_esdf_snapshot` | Immutable in-core field bundles and provenance metadata validation     |

## Dependencies

| Dependency | Version | Required | License |
| ---------- | ------- | -------- | ------- |
| CMake      | >= 3.10 | Build    | BSD-3-Clause |
| Eigen3     | >= 3.3  | Required | MPL-2.0 |
| Threads    | System  | Build    | System  |

## Standalone build and test

`tsdf_esdf_cpu` has no ROS 2 dependency and can be built directly with CMake:

```bash
cmake -S tsdf_esdf_cpu -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DTSDF_ESDF_BUILD_EXAMPLES=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
cmake --install build --prefix /opt/tsdf_esdf
```

## Build options

| Option                                | Default | Purpose                                                   |
| ------------------------------------- | ------- | --------------------------------------------------------- |
| `BUILD_TESTING`                       | `ON`    | Build and register the CTest unit test suite              |
| `TSDF_ESDF_BUILD_EXAMPLES`            | `OFF`   | Build standalone `hello_world` and `esdf_consumer` demos  |
| `TSDF_ESDF_ENABLE_NATIVE_OPTIMIZATION`| `OFF`   | Enable `-O3 -march=native -mtune=native`                  |
| `TSDF_ESDF_ENABLE_AVX2`               | `OFF`   | Compile the optional AVX2 TSDF kernel on x86-64           |
| `TSDF_ESDF_FORCE_SSE2_PROFILE`        | `OFF`   | Restrict x86-64 TSDF target to portable SSE2              |
| `TSDF_ESDF_DISABLE_AUTO_VECTORIZATION`| `OFF`   | Build scalar comparison profile (`-fno-tree-vectorize`)   |
| `TSDF_ESDF_ENABLE_SANITIZERS`         | `OFF`   | Enable AddressSanitizer and UndefinedBehaviorSanitizer    |

See [../../../../GLOSSARY.md](../../../../GLOSSARY.md) for canonical domain terms.
