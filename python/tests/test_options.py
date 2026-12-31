"""gravity_align, vel_convention, keep_points and the body-frame gravity build, on a standing sensor."""
import numpy as np
import pytest

from se3_lio import SE3LIO, SE3LIOConfig, load_node_params
from se3_lio import se3_lio_pybind as lio

# The noise of config/*.yaml, see test_deskew.py.
MODES = {"uncertainty": dict(lidar_range_noise=0.02, lidar_angle_noise=0.1), "constant": dict(point_uncertainty=False)}
# The walls are off the borders of the 1 m voxels: a wall on a border is split between two voxels and tilts the pose.
ROOM = np.random.default_rng(0).uniform(-15.0, 15.0, (6000, 3))
ROOM[:2000, 2], ROOM[2000:4000, 0], ROOM[4000:, 1] = -1.5, 12.3, -9.4


def _run(up=(0.0, 0.0, 1.0), frames=30, **config):
    odom = SE3LIO(SE3LIOConfig(**config), np.eye(4))
    imu = np.zeros((20, 7))
    imu[:, 1:4] = 9.81 * np.asarray(up)
    for k in range(frames):
        imu[:, 0] = 0.1 * k + np.linspace(0.0, 0.095, 20)
        noise = np.random.default_rng(k).normal(0.0, 0.01, ROOM.shape)
        state, _ = odom.register_frame(ROOM + noise, np.linspace(0.0, 0.095, len(ROOM)), imu, 0.1 * k)
    assert odom.is_initialized
    return odom, state


TILTS = {
    "level": [0.0, 0.0, 1.0],
    "z_down_pitched": [-np.sin(0.17), 0.0, -np.cos(0.17)],
    "x_up": [1.0, 0.0, 0.0],
    "x_down": [-1.0, 0.0, 0.0],
}


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("vel_convention", ["world", "local"])
@pytest.mark.parametrize("up", TILTS.values(), ids=TILTS)
def test_gravity_align(mode, vel_convention, up):
    _, state = _run(up, gravity_align=True, vel_convention=vel_convention, **MODES[mode])
    R = state.pose[:3, :3]
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-6) and np.linalg.det(R) > 0
    assert np.allclose(R @ up, [0.0, 0.0, 1.0], atol=1e-2)
    if abs(up[0]) < 0.99:  # x = IMU x on the horizon
        assert abs(R[1, 0]) < 1e-2 and R[0, 0] > 0
    grav = R @ state.grav if lio.BODY_GRAVITY else state.grav
    assert np.allclose(grav, [0.0, 0.0, -9.81], atol=0.1)


@pytest.mark.parametrize("mode", MODES)
def test_default_start_is_the_imu_frame(mode):
    up = TILTS["z_down_pitched"]
    _, state = _run(up, **MODES[mode])
    assert np.allclose(state.pose, np.eye(4), atol=1e-2)
    assert np.allclose(state.grav, -9.81 * np.asarray(up), atol=0.1)


def test_unknown_vel_convention():
    with pytest.raises(ValueError):
        SE3LIO(SE3LIOConfig(vel_convention="body"))


@pytest.mark.parametrize("mode", MODES)
def test_export_map(mode):
    off, state_off = _run(**MODES[mode])
    on, state_on = _run(voxel_map_keep_points=True, voxel_map_max_point_size=50, **MODES[mode])
    _, state_ref = _run(voxel_map_max_point_size=50, **MODES[mode])
    assert np.array_equal(state_on.pose, state_ref.pose)  # odometry does not see the kept points
    points = on.export_map()
    assert points.shape[1] == 3 and np.isfinite(points).all()
    walls = np.abs(points - [12.3, -9.4, -1.5]).min(axis=1)
    assert np.percentile(walls, 99) < 0.1
    assert len(np.unique(points, axis=0)) == len(points)  # no point is returned twice
    voxels = len(np.unique(np.floor(points), axis=0))
    assert voxels > 0.95 * len(np.unique(np.floor(ROOM), axis=0))
    if mode == "constant":  # the planes live on running sums
        assert len(off.export_map()) < 0.1 * len(points)


def test_yaml_keys(tmp_path):
    path = tmp_path / "params.yaml"
    path.write_text("gravity_align: true\nsensors: {imu: {vel_convention: local}}\nvoxel_map: {keep_points: true}\n")
    config = load_node_params(path)["config"]
    assert config.gravity_align and config.vel_convention == "local" and config.voxel_map_keep_points
    path.write_text("{}")
    assert load_node_params(path)["config"] == SE3LIOConfig()
