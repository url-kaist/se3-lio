"""High-level Python API over the raw pybind module."""

import numpy as np

from se3_lio.pybind import se3_lio_pybind as _pb
from se3_lio.config import SE3LIOConfig


class SE3LIO:
    """SE(3) LiDAR-Inertial Odometry.

    Wraps the C++ core. `register_frame` reproduces the ROS2 node's per-frame
    data path (build measurement -> apply LiDAR extrinsic -> sort points by
    relative timestamp -> estimatePose) and returns the updated state.
    """

    def __init__(self, config: SE3LIOConfig = None, lidar_extrinsic=None):
        self.config = config if config is not None else SE3LIOConfig()
        self.extrinsic = np.eye(4) if lidar_extrinsic is None else np.asarray(
            lidar_extrinsic, dtype=float
        )
        self._odom = _pb._SE3LIO(self.config.to_pybind(), self.extrinsic)

    def register_frame(self, points, point_times, imu, frame_stamp):
        """Run one odometry step.

        points:      (N, 3) float xyz in the LiDAR frame
        point_times: (N,)   float per-point time offset from frame start [s]
        imu:         (M, 7) float rows of [t, ax, ay, az, gx, gy, gz]
        frame_stamp: float, absolute start time of the scan [s]
        Returns ``(state, cloud)``:
          state: pybind _State (pose, vel, bg, ba, grav, covariance, ...)
          cloud: (N, 3) deskewed scan points in the body frame (post-extrinsic).
        """
        return self._odom._register_frame(
            np.ascontiguousarray(points, dtype=float),
            np.ascontiguousarray(point_times, dtype=float).ravel(),
            np.ascontiguousarray(imu, dtype=float),
            float(frame_stamp),
        )

    @property
    def is_initialized(self) -> bool:
        """IMU/gravity init done (20+ samples); before that register_frame returns the start pose
        (identity, or the levelled IMU attitude with ``gravity_align``)."""
        return self._odom.is_initialized

    def export_map(self):
        """Points of the local map in the world frame, (N, 3). Needs ``voxel_map_keep_points``;
        without it only the points the voxels still hold for their own use are returned."""
        return self._odom._export_map()
