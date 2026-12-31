# Changelog

## Unreleased

All new options are off by default, and the default trajectories do not change.

### Added
- `gravity_align` (default `false`). `true` starts with the world z axis up and x along
  the horizontal part of the IMU x axis. The IMU mounting goes into the first pose.
- `sensors.imu.vel_convention` (default `world`). `local` defines the velocity error as
  `v = v_hat + dv`, the form the propagation Jacobian is derived for.
- `voxel_map.keep_points` (default `false`) and `SE3LIO.export_map()`: the points of the
  local map in the world frame.
- CMake option `SE3_LIO_BODY_GRAVITY` (default `OFF`): gravity as a body-frame state
  with three components.
- `python/tests/test_jacobian.py`.

## 0.4.1 (2026-12-30)

The first 0.4 release on PyPI. The code is the same as in 0.4.0, whose wheel build
failed.

### Fixed
- The wheel build installs a prebuilt numpy for its import test. The test stopped on
  Python 3.12, where the newest numpy has no wheel for the build image.
- The build on `main` and on pull requests also tests Python 3.12.

## 0.4.0 (2026-12-30)

The default is still the method of the paper. Its trajectories change because of
the fixes below, for better or worse depending on the drive (see Results).

### Added
- `point_uncertainty` (default `true`). `false` selects a constant residual
  weight, a match gate of `sqrt(range) / 9` and planes fit from running sums.
- `deskew_uncertainty` (default `true`). `false` leaves UAMC out of the point
  covariance. It is not read when `point_uncertainty` is `false`.
- `downsample.map_resolution` (default `-1.0`, the registration scan). A positive
  value downsamples the scan separately for the map; `0.0` keeps the full density.
- `SE3LIO.is_initialized`: whether the IMU and gravity initialisation is done.
- `config/boreas.yaml`.
- `python/tests/test_deskew.py`.

### Fixed
- The motion correction inside a scan used the IMU inputs of the first scans of
  the drive instead of those of the scan itself.
- An IMU gap longer than 0.5 s no longer makes the velocity run away: the pose is
  held and the velocity set to zero. This assumes that the platform stood still.
- The scan after such a gap is no longer motion-corrected with the old velocity:
  the points measured inside the gap keep the held pose, and UAMC adds no rotation
  there.
- A point no longer loses the plane it matched when a later voxel at the last
  layer holds no plane.
- The measurement Jacobian has 6 columns instead of 12, of which 6 were never set.
  A build with Eigen assertions stopped there.
- A scan that leads to a non-finite state is dropped with a message on stderr.
- The C++ measurement synchronizer drops empty scans.
- The same input gives the same trajectory on every core of a hybrid CPU, and the
  IMU initialisation no longer starts from uninitialised memory.

### Changed
- `docker/python` builds the package from the source tree instead of installing
  the PyPI wheel.

### Results
TartanDrive, `point_filter_num: 4`, `half_map_size: 500`, 1 thread. Before is
commit `e993b21`. Before and default add the registration scan (0.5 m) to the map;
the constant weight was run with `map_resolution: 0.25`. ATE is after SE(3)
alignment.

| Drive | ATE [m]: before | default | constant | RPE 10 m [m]: before | default | constant | Peak memory [MB]: before | default | constant |
|---|---|---|---|---|---|---|---|---|---|
| 2023-09-12-12-53-32 | 2.502 | 2.364 | 1.407 | 0.292 | 0.292 | 0.289 | 3669 | 3666 | 457 |
| 2023-09-12-13-42-26 | 13.208 | 6.020 | 2.161 | 0.804 | 0.476 | 0.460 | 1345 | 1363 | 272 |
| 2023-09-12-13-11-44 | 3.787 | 2.999 | 1.576 | 0.384 | 0.391 | 0.197 | 1281 | 1278 | 242 |
| 2023-09-13-18-09-45 | 2.177 | 2.187 | 0.839 | 1.121 | 1.141 | 0.221 | 1867 | 1859 | 261 |

The ATE is sensitive to rounding: the change from 12 to 6 columns only reorders the
floating-point sums, and it moved the ATE of a drive by up to 1.5 m (default) and
0.8 m (constant). RPE 10 m moved by at most 0.012 m. Small ATE differences in this
table therefore do not rank the methods.
