# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.3.1](https://github.com/jettify/uf-ahrs/compare/v0.3.0...v0.3.1) - 2026-12-25

### Added

- Faster filtered Mahony.

### Other

- Update performance numbers.
- Port perf improvements.
- Convert clip to webp
- Mention optimizaton settings.
- Update perf table.
- Add mahony and madgwick examples with vqf prefiltering.
- Add plots with RMSE per each trial
- Add example how to use external heading.

## [0.3.0](https://github.com/jettify/uf-ahrs/compare/v0.2.2...v0.3.0) - 2026-11-14

### Added

- Rework broad score and stats.
- VQF style acceleration filtering for Madgwic and Mahony
- Quaternion integration instead of Euler.
- Slope and magnitude aware calibration.
- External heading correction.
- Initial gyro calibration.

### Other

- New speedybee demo and updated tbs lucid.
- Bump dependenncies.
- Update readme.
- Update gyro bias estimation explanation.
- Reformat with nightly formatter for better diff.
- Upgrade dependencies.

## [0.2.2](https://github.com/jettify/uf-ahrs/compare/v0.2.1...v0.2.2) - 2026-10-01

### Added

- Add params getters and setters to Madgwick and Mahony
- Add inertial and magnetometer calibration models
- Add sensor axis remap
- Implement variable trait for madgwick and mohony filters.
- Add variable integration step trait.

### Other

- Updated dependencies.
- Address pedantic lints.
- Add exampe for variable dt integration.
- Upgrade idsp. ([#41](https://github.com/jettify/uf-ahrs/pull/41))

## [0.2.1](https://github.com/jettify/uf-ahrs/compare/v0.2.0...v0.2.1) - 2026-05-29

### Other

- nalgebra bump to 0.35 ([#40](https://github.com/jettify/uf-ahrs/pull/40))
- Remove reference to uncommited benchmark.
- Add performance estimates on hardware. ([#39](https://github.com/jettify/uf-ahrs/pull/39))
- Add vqf doc strings.
- Add madgwick doc strings
- Add inline documentation for main trait and Mahomy filter. ([#38](https://github.com/jettify/uf-ahrs/pull/38))
- Add link to original implementation.
- Add more elaborate example that uses syntetic data.
- Clarify sensor data units in README ([#36](https://github.com/jettify/uf-ahrs/pull/36))
- Address more pednatic lints. ([#34](https://github.com/jettify/uf-ahrs/pull/34))

## [0.2.0](https://github.com/jettify/uf-ahrs/compare/v0.1.1...v0.2.0) - 2026-03-07

### Other

- Clarify readme. ([#32](https://github.com/jettify/uf-ahrs/pull/32))
- [**breaking**] Rename VqfParameters to VqfParams ([#30](https://github.com/jettify/uf-ahrs/pull/30))

## [0.1.1](https://github.com/jettify/uf-ahrs/compare/v0.1.0...v0.1.1) - 2026-03-03

### Fixed

- Handle zero tau correctly. ([#18](https://github.com/jettify/uf-ahrs/pull/18))

### Other

- Update demo section in README
- Add video clip ([#29](https://github.com/jettify/uf-ahrs/pull/29))
- Explain evaluation in README. ([#28](https://github.com/jettify/uf-ahrs/pull/28))
- More test coverage for vqf. ([#27](https://github.com/jettify/uf-ahrs/pull/27))
- Add more test for coverage. ([#25](https://github.com/jettify/uf-ahrs/pull/25))
- Strict lints. ([#24](https://github.com/jettify/uf-ahrs/pull/24))
- Do not use indexes in VQF to avoid panics. ([#23](https://github.com/jettify/uf-ahrs/pull/23))
- Avoid using indexes in Madgwick to minimize risk of panics. ([#22](https://github.com/jettify/uf-ahrs/pull/22))
- Avoid indexing for better safety in Mahony algo. ([#21](https://github.com/jettify/uf-ahrs/pull/21))
- Upgrade idsp library. ([#20](https://github.com/jettify/uf-ahrs/pull/20))
- Avoid using indexes in madgwick ([#19](https://github.com/jettify/uf-ahrs/pull/19))
- More numericaly stable Kalman implementation.
- Upgrade idsp library.
- Share tests across algos to increase coverage. ([#17](https://github.com/jettify/uf-ahrs/pull/17))
- Correct REAMDE links add docs reference.
- release v0.1.0 ([#15](https://github.com/jettify/uf-ahrs/pull/15))

## [0.1.0](https://github.com/jettify/uf-ahrs/releases/tag/v0.1.0) - 2026-02-08

### Added

- Setup release proccess. ([#14](https://github.com/jettify/uf-ahrs/pull/14))
- Score all algorithms against dataset. ([#7](https://github.com/jettify/uf-ahrs/pull/7))
- Rework filters constructors. ([#6](https://github.com/jettify/uf-ahrs/pull/6))
- Use Duration type for dt.
- VQF filter ([#5](https://github.com/jettify/uf-ahrs/pull/5))
- Rework evaluation code for algorithms.
- Add set orientation to the interface for easier testing.
- Add orientation to ahrs trait.
- Do not borrow stack allocated items.
- Experiment with madgwick
- Experiment with madgwick
- Add new ahrs trait.
- Function to estimate initial orientation.
- Add magnetometer correction.
- First iterration for implementation.
- Add justfile
- Basic project setup
- Initial commit

### Fixed

- Fix bias correction in vqf. ([#13](https://github.com/jettify/uf-ahrs/pull/13))
- Align quat_from_acc_mag function wit known data points.
- Fixed initial estimation of quaternion.

### Other

- Updae cargo toml and readme. ([#12](https://github.com/jettify/uf-ahrs/pull/12))
- Add license file. ([#11](https://github.com/jettify/uf-ahrs/pull/11))
- Add simple example, and minor cleanup. ([#10](https://github.com/jettify/uf-ahrs/pull/10))
- Update reame with references. ([#9](https://github.com/jettify/uf-ahrs/pull/9))
- Make LPF more readable. ([#8](https://github.com/jettify/uf-ahrs/pull/8))
- refactor VQF to use duration for sample rate.
- Cleanup rebase issues.
- Better naming for default parameters in filters.
- Clean filters implementation.
- Add cargo audio CI job
- Improve justfile and evaluation logic.
- Add script to convert evaluation data to parquet.
- Move quat_from_acc_mag to example.
- Address lint and improve try_normalize usage.
- Add basic github CI
- Mahony tests cleanup
- Add basic  description to readme
- Cover with more test casess.
