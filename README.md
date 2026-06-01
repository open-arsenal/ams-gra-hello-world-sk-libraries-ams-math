# AMS Math

> Common C++ math utility library containing helpful functions, types, and geometry classes used across projects.

## Contents

- [Features](#features)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [CMake Vendoring](#cmake-vendoring)
- [Validation](#validation)
- [License](#license)

## Features

- **Linear Algebra**: Vectors, Matrices, and Covariance classes (backed by Boost uBLAS).
- **Geometry**: Reference frames, coordinate transforms, quaternions, LLA (Latitude, Longitude, Altitude), and Range-Azimuth-Elevation.
- **Units**: Strongly-typed structures for Time, Distance, Angles, Velocity, and Temperature.
- **Utilities**: MinMax helpers, mathematical constants, and frequency band definitions.

## Prerequisites

- C++20 compiler
- CMake 3.15+
- Boost (`boost-devel` / `libboost-dev` for headers)
- `cppcheck` and `clang-tidy` for `make check`
- Docker or another compatible container runtime for container validation

## Installation

Ensure Boost is installed on your system. You can build the static library directly:

```bash
cmake -S . -B build
cmake --build build
```

## CMake Vendoring

Add this repository with `add_subdirectory()` and link the `ams_math` target:

```cmake
add_subdirectory(ams-math)
target_link_libraries(your_target PRIVATE ams_math)
```

The target exports the `include/` directory and links against `Boost::boost`.

## Validation

Build the project locally:

```bash
make build
```

Run release validation, including cppcheck and clang-tidy:

```bash
make check
```

Run the same validation in the project container:

```bash
docker build -t ams-math -f Containerfile .
```

Or with Podman:

```bash
podman build -t ams-math -f Containerfile .
```

## License

This project is licensed under the Apache License 2.0 - see the [LICENSE](LICENSE) and [INTENT.md](INTENT.md) files for details.
