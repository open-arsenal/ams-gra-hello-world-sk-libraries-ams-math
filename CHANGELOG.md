# Changelog

All notable changes to Hello World Starter Kit (HWSK) `libraries/ams-math` will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Calendar Versioning](https://calver.org/) (`vYYYY.MM.NN`).

## [v2026.11.01](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/releases/v2026.11.01) ([diff](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.10.02...v2026.11.01))

### Added

- Project icon asset (`docs/ams-math-icon.png`).

### Changed

- Upgraded container base images to AlmaLinux 10.2.
- Tightened C++ static analysis by removing a stale `cppcheck` suppression.

## [v2026.10.02](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/releases/v2026.10.02) ([diff](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.10.01...v2026.10.02))

### Added

- Contributor guide (`CONTRIBUTING.md`) and standardized `Makefile` verification gates.

### Changed

- Updated `README.md` build and validation documentation and adopted centralized CI builder caching.

## [v2026.10.01](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/releases/v2026.10.01) ([diff](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.06.01...v2026.10.01))

### Added

- Multi-architecture CI build pipeline and configurable CMake unit test builds.

### Changed

- Pinned AlmaLinux 10.1 container base image.

### Fixed

- Replaced unsafe pointer-arithmetic indexing in `AzEl` and `RangeAzEl` with bounds-checked `switch` dispatch.

## [v2026.06.01](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/tags/v2026.06.01)

### Added

- Initial release.

---

## Releases

- **[v2026.11.01](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/releases/v2026.11.01)** ([diff](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.10.02...v2026.11.01))
- **[v2026.10.02](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/releases/v2026.10.02)** ([diff](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.10.01...v2026.10.02))
- **[v2026.10.01](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/releases/v2026.10.01)** ([diff](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.06.01...v2026.10.01))
- **[v2026.06.01](https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/tags/v2026.06.01)**

[v2026.11.01]: https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.10.02...v2026.11.01
[v2026.10.02]: https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.10.01...v2026.10.02
[v2026.10.01]: https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/compare/v2026.06.01...v2026.10.01
[v2026.06.01]: https://gitlab.com/open-arsenal/ams-gra/hello-world-sk/libraries/ams-math/-/tags/v2026.06.01
