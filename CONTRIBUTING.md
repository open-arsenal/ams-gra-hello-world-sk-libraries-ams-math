# Contributing to AMS Math

## Prerequisites

Install the following tools for container builds and version control:

- [Podman](https://podman.io/getting-started/installation) (or Docker)
- Git
- GNU Make

Install the following host tools to run Make targets natively:

- CMake 3.15 or newer (required by [`CMakeLists.txt`](CMakeLists.txt))
- A C++20 compiler such as `g++` or `clang++` (matching `cxx_std_20` in [`CMakeLists.txt`](CMakeLists.txt))
- Boost development headers (`Boost::boost` / `boost-devel`, required for Boost uBLAS linear algebra backing)
- `ctest` (included with CMake and invoked by `make test`)
- `cppcheck` and `clang-tidy` (`clang-tools-extra`, invoked by `make lint` for C++ static analysis)

For containerized verification and continuous integration, [`Containerfile`](Containerfile) defines a multi-stage build on the AlmaLinux builder and micro runtime base images configured in [`Containerfile`](Containerfile) and [`.gitlab-ci.yml`](.gitlab-ci.yml). The `deps` stage installs `epel-release`, `gcc-c++`, `make`, `cmake`, `git`, `clang-tools-extra`, `cppcheck`, and `boost-devel`. The `builder` stage runs `make gate` inside `/build`. The `runtime` stage copies `/build/build/libams_math.a` and `/build/include/` into `/usr/local/lib/` and `/usr/local/include/`.


## Building and testing locally

Agile Mission Suite (AMS) Math uses [`Makefile`](Makefile) as its verification entry point. By default, [`Makefile`](Makefile) sets `BUILD_DIR ?= build`, `CMAKE ?= cmake`, `CTEST ?= ctest`, `CPPCHECK ?= cppcheck`, and `CLANG_TIDY ?= clang-tidy`.

```bash
# Run the full verification gate (check and audit) before opening a Merge Request (MR)
make gate

# Run the host verification gate alias
make host-gate

# Run static analysis and CTest suites
make check

# Configure the CMake build tree in build/
make configure

# Configure and compile libams_math.a and unit test executables
make build
make all

# Build and run the CTest unit test suite
make test

# Run cppcheck and clang-tidy static analysis across include/ and src/
make lint

# Verify that required root governance files exist
make audit

# Remove the build/ directory
make clean
```

| Target | Command / behavior |
|---|---|
| `make gate` | Runs `check` (`lint` and `test`) and `audit`. Run this target before opening an MR. |
| `make host-gate` | Alias for `make gate`. |
| `make check` | Runs `lint` and `test`. |
| `make configure` | Configures the CMake build directory (`cmake -S . -B build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`). |
| `make build` / `make all` | Runs `configure` and builds `ams_math` and unit test targets (`cmake --build build --parallel`). |
| `make test` | Runs `build`, then runs `ctest --test-dir build --output-on-failure`. |
| `make lint` | Runs `configure`, runs `cppcheck --enable=warning,style,performance,portability --check-level=exhaustive --suppress=objectIndex --suppress=duplInheritedMember --suppress=knownConditionTrueFalse --suppress=variableScope --suppress=shadowFunction --error-exitcode=1 -I include/ include/ src/`, and runs `find src -name "*.cpp" \| xargs -I {} clang-tidy -p build {} -- -Iinclude -std=c++20`. |
| `make audit` | Verifies that `LICENSE` (or `LICENSE.md`), `INTENT.md`, `README.md`, and `CONTRIBUTING.md` exist at the repository root. |
| `make clean` | Removes the `build` directory (`rm -rf build`). |


### Containerized verification and image builds

Run Podman with [`Containerfile`](Containerfile) to verify changes in the container environment or build the runtime image:

```bash
# Build the builder stage and run make gate inside the container
podman build --target builder -t ams-math-builder:local -f Containerfile .

# Build the multi-stage runtime image containing libams_math.a and /usr/local/include/math
podman build -t ams-math -f Containerfile .
```


## Code style and testing guidelines

### Code style and linting

- Write standard C++20 code (`cxx_std_20` in [`CMakeLists.txt`](CMakeLists.txt) and `CMAKE_CXX_STANDARD 20`, `CMAKE_CXX_EXTENSIONS OFF` in [`tests/CMakeLists.txt`](tests/CMakeLists.txt)).
- Place public headers under `include/math/` in `namespace ams::util::math` (or a nested namespace such as `geometry`, `linearalgebra`, `constants`, `coordinateTransform`, or `observationMatrix`). Place implementation files under `src/`.
- Begin new header files (`.h`) with `#pragma once` (existing headers in `include/math/` use `#pragma once` or `#ifndef` include guards).
- Keep all headers and sources warning-free under `make lint` (`cppcheck` and `clang-tidy`).
- Document public classes, coordinate frames, units, and functions with Doxygen comments (`/// \class` or `/// @class`, `/// \brief` or `/// @brief`, `/// \param` or `/// @param`, and `/// \return` or `/// @return`).


### Testing guidelines

- Test observable mathematical behavior, coordinate conversions, angle wrapping, covariance transforms, and boundary conditions rather than internal implementation details.
- Register new C++ unit test executables in [`tests/CMakeLists.txt`](tests/CMakeLists.txt) with `add_ams_math_test(<target> <source>)`. Current CTest suites include `test_math_baseline`, `test_range_az_el`, `test_aspect_lead_angle`, `test_dcm_transforms`, `test_utctime`, and `test_refframe`.
- Do not grep source code, logs, or command output as test assertions.
- Do not test file existence or repository directory structure in C++ unit tests.
- Cover one logical concept per test with a descriptive name.


## Merge request guidelines

Before opening an MR, verify the following items:

1. **Full gate passes:** Run `make gate`. Confirm that `check` (`lint` and `test`) and `audit` succeed.
2. **Static analysis is clean:** Run `make lint`. Confirm that `cppcheck` and `clang-tidy` report zero errors across `include/` and `src/`.
3. **Unit tests cover the change:** Add or update unit tests in `tests/` for new math utilities, coordinate transforms, or edge cases.
4. **Container build succeeds:** If you modify headers, sources, build files, or [`Containerfile`](Containerfile), run `podman build -t ams-math -f Containerfile .`.
5. **Documentation is updated:** If you change public interfaces or build workflows, update [`README.md`](README.md) and Doxygen comments.
6. **Commit messages are clear:** Describe what changed and why.


On merge requests and the default branch, the CI pipeline ([`.gitlab-ci.yml`](.gitlab-ci.yml) via `ci-components/hwsk-service`) runs these stages:

- Builds `amd64` and `arm64` builder images (`build-builder-amd64` and `build-builder-arm64`) with content-addressable base caching (`builder:base-<hash>-<arch>`).
- Runs `make gate` in the `validate` stage (`validate-amd64` and `validate-arm64`).
- Builds `amd64` and `arm64` runtime images (`build-runtime-amd64` and `build-runtime-arm64`) and publishes `/build/build/libams_math.a`.
- Runs container scanning, secret detection, Static Application Security Testing (SAST), and Infrastructure as Code (IaC) SAST in the `security` stage.
- Assembles multi-architecture builder and runtime manifests (`manifest-builder` and `manifest-runtime`).
- Generates CycloneDX Software Bill of Materials (SBOM) artifacts (`sbom-amd64` and `sbom-arm64`).


All required CI jobs must pass before merge.


## Licensing

AMS Math is licensed under the Apache License 2.0. See [`LICENSE`](LICENSE) and [`INTENT.md`](INTENT.md).

`make audit` verifies that `LICENSE` (or `LICENSE.md`), `INTENT.md`, `README.md`, and `CONTRIBUTING.md` exist at the repository root.
