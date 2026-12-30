"""Motion correction inside a scan must use the IMU samples of that scan. The body stands still, then turns; the points are
fixed in the world, so after the correction they must lie where the body sees them at the end of the scan."""
import numpy as np
import pytest

from se3_lio import SE3LIO, SE3LIOConfig

RANGE = 30.0  # m

# The range and angle noise of config/*.yaml. The SE3LIOConfig defaults are far smaller, and with them the velocity
# estimate of this small synthetic scene jitters by a few cm/s, which is enough to mix up the points (named by height).
NOISE = dict(lidar_range_noise=0.02, lidar_angle_noise=0.1)
MODES = {
    "uamc": NOISE,
    "no_uamc": dict(deskew_uncertainty=False, **NOISE),
    "constant": dict(point_uncertainty=False),
}


def _errors(mode, yaw, rate_hz, overlap, still_s, scans=30, period=0.1, n=2000):
    """Error (m) of every corrected point of the scans that turn, and whether it was measured before the previous scan's end."""
    odom = SE3LIO(SE3LIOConfig(downsample_resolution=0.001, map_downsample_resolution=0.0, **MODES[mode]), np.eye(4))
    t_imu = np.arange(-0.5 / rate_hz, scans * period + 0.5, 1.0 / rate_hz)
    gyro = (yaw(t_imu + 1e-5) - yaw(t_imu - 1e-5)) / 2e-5
    err, before = [], []
    for k in range(scans):
        beg = k * period - (overlap if k else 0.0)
        end = (k + 1) * period - 1e-4
        dt = np.linspace(0.0, end - beg, n)
        a = np.random.default_rng(k).uniform(-np.pi, np.pi, n)
        z = np.linspace(-3, 3, n)  # names the point
        c, s = np.cos(yaw(beg + dt)), np.sin(yaw(beg + dt))
        x, y = RANGE * np.cos(a), RANGE * np.sin(a)
        body = np.c_[c * x + s * y, -s * x + c * y, z]
        m = (t_imu >= k * period) & (t_imu < end)  # each sample is handed over once, as the pipeline does
        imu = np.zeros((m.sum(), 7))
        imu[:, 0], imu[:, 3], imu[:, 6] = t_imu[m], 9.81, gyro[m]
        _, cloud = odom.register_frame(body, dt, imu, beg)
        if k * period < still_s + 0.5:
            continue
        i = np.clip(np.round((cloud[:, 2] + 3) / 6 * (n - 1)).astype(int), 0, n - 1)
        ce, se = np.cos(yaw(end)), np.sin(yaw(end))
        want = np.c_[ce * x[i] + se * y[i], -se * x[i] + ce * y[i]]
        err.append(np.linalg.norm(cloud[:, :2] - want, axis=1))
        before.append(beg + dt[i] < k * period - 1e-4)
    return np.concatenate(err), np.concatenate(before)


def _rms(e):
    return np.sqrt((e**2).mean())


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("rate_hz", [100, 200, 400])
@pytest.mark.parametrize("yaw_rate", [0.1, 0.3, 0.6])
@pytest.mark.parametrize("overlap", [0.0, 0.03])
def test_steady_turn(mode, rate_hz, yaw_rate, overlap):
    err, _ = _errors(mode, lambda t: yaw_rate * np.maximum(0.0, t - 1.0), rate_hz, overlap, 1.0)
    assert _rms(err) < 0.01


@pytest.mark.parametrize("mode", MODES)
def test_backward_steps_use_their_own_input(mode):
    # The yaw rate changes quickly, so the input of a neighbouring step is wrong by up to 4 cm at 30 m.
    w = 2 * np.pi * 3.0
    yaw = lambda t: np.where(t > 1.0, 1.5 / w * (1 - np.cos(w * (t - 1.0))), 0.0)
    err, before = _errors(mode, yaw, 200, 0.03, 1.0)
    assert before.sum() > 1000
    print(f"rms before the last state {_rms(err[before]):.4f} m, after it {_rms(err[~before]):.4f} m")
    assert _rms(err[before]) < 0.01
    assert _rms(err[~before]) < 0.01


@pytest.mark.parametrize("mode", MODES)
def test_imu_gap_holds_the_points(mode):
    # The body drives at 2 m/s, then the IMU and the scans stop for 1 s, and it stands still from then on. The first scan
    # after the gap starts before its first IMU sample, and none of its points may be moved.
    odom = SE3LIO(SE3LIOConfig(downsample_resolution=0.001, map_downsample_resolution=0.0, **MODES[mode]), np.eye(4))
    period, gap_beg, gap, overlap, n = 0.1, 2.5, 1.0, 0.06, 4000
    pos = lambda t: np.interp(t, [1.0, 2.0], [0.0, 1.0]) ** 2 + 2.0 * (np.clip(t, 2.0, gap_beg) - 2.0)  # x of the body
    a = np.random.default_rng(0).uniform(-np.pi, np.pi, n)
    z = np.linspace(-3, 3, n)  # names the point

    def scan(beg, t0, end):
        dt = np.linspace(0.0, end - beg, n)
        body = np.c_[RANGE * np.cos(a) - pos(beg + dt), RANGE * np.sin(a), z]
        t_imu = np.arange(t0 + 0.0025, end, 0.005)
        imu = np.zeros((len(t_imu), 7))
        imu[:, 0], imu[:, 3] = t_imu, 9.81
        imu[:, 1] = np.where((t_imu > 1.0) & (t_imu < 2.0), 2.0, 0.0)
        state, cloud = odom.register_frame(body, dt, imu, beg)
        return body, beg + dt < t_imu[0] - 1e-4, state, cloud

    for k in range(round(gap_beg / period)):
        *_, state, _ = scan(k * period, k * period, (k + 1) * period - 1e-4)
    assert np.linalg.norm(state.vel) > 1.0

    restart = gap_beg + gap
    body, in_gap, _, cloud = scan(restart - overlap, restart, restart + period - 1e-4)
    i = np.clip(np.round((cloud[:, 2] + 3) / 6 * (n - 1)).astype(int), 0, n - 1)
    err, in_gap = np.linalg.norm(cloud[:, :2] - body[i, :2], axis=1), in_gap[i]
    assert in_gap.sum() > 1000
    print(f"max in the gap {err[in_gap].max():.4f} m, after it {err[~in_gap].max():.4f} m")
    assert err[in_gap].max() < 0.01
    assert err[~in_gap].max() < 0.01
