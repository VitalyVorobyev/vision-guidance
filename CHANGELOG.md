# Changelog

All notable changes to `vision-guidance` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added
- Rust workspace scaffold (`Cargo.toml`, `rust-toolchain.toml`, `.github/workflows/ci.yml`, `LICENSE-MIT`, `LICENSE-APACHE`).
- Self-contained BSD-3-Clause UR5e kinematic model assets (`assets/robots/ur5e/`).
- Long-term context documentation: `AGENTS.md`, `CLAUDE.md`, `CONTRIBUTING.md`, `docs/dev/system-design.md`, `docs/dev/status.md`, `docs/dev/upstream-gaps.md`, and ADRs 0001–0003.
- Crate `vg-core`: frame/unit utilities, `CalibrationBridge` (`vision-calibration-core` <-> `vision-metrology::metric`), `TrueCalibration`/`AssumedCalibration` isolation, `DeterministicRng`, and `ExperimentLog` schema.
