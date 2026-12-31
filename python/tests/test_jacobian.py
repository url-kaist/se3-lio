"""Central differences against the Jacobians F_x and F_w of one IMU step, for vel_convention "local". The Jacobians are
first order in dt, so the error of every block must fall as dt^2."""
import numpy as np
import pytest

from se3_lio import se3_lio_pybind as lio

N = 18 if lio.BODY_GRAVITY else 17
BLOCKS = {"POS": slice(0, 3), "ROT": slice(3, 6), "VEL": slice(6, 9), "B_G": slice(9, 12), "B_A": slice(12, 15),
          "GRAV": slice(15, N)}
NOISE = {"GYRO": slice(0, 3), "ACC": slice(3, 6)}  # the bias random walk is not part of the predicted mean


def _rot(v):
    th = np.linalg.norm(v)
    x, y, z = v / th
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def _random_step(seed):
    rng = np.random.default_rng(seed)
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = _rot(rng.normal(size=3)), rng.normal(size=3)
    bg, ba = rng.normal(size=3) * 0.01, rng.normal(size=3) * 0.1
    grav_world = _rot(rng.normal(size=3) * 0.05) @ [0.0, 0.0, -9.81]
    grav_body = pose[:3, :3].T @ grav_world
    state = lio._make_state(pose, rng.normal(size=3) * 3.0, bg, ba, grav_body if lio.BODY_GRAVITY else grav_world)
    return state, rng.normal(size=3) * 0.5 + bg, -grav_body + rng.normal(size=3) + ba


def _errors(state, gyro, acc, dt, h=1e-6):
    base, F, G = lio._predict_step(state, gyro, acc, dt)

    def column(plus, minus):
        return (lio._boxminus(plus, base, True) - lio._boxminus(minus, base, True)) / (2 * h)

    def moved(d):
        return lio._predict_step(lio._boxplus(state, d, True), gyro, acc, dt)[0]

    def noisy(n):  # true input = measured input - noise
        return lio._predict_step(state, gyro - n[:3], acc - n[3:], dt)[0]

    F_num = np.stack([column(moved(d), moved(-d)) for d in np.eye(N) * h], 1)
    G_num = np.stack([column(noisy(n), noisy(-n)) for n in np.eye(6) * h], 1)
    out = {f"F({r},{c})": np.abs(F_num - F)[R, C].max() for r, R in BLOCKS.items() for c, C in BLOCKS.items()}
    out.update({f"G({r},{c})": np.abs(G_num - G[:, :6])[R, C].max() for r, R in BLOCKS.items() for c, C in NOISE.items()})
    return out


@pytest.mark.parametrize("seed", range(5))
def test_jacobians_match_the_local_velocity_error(seed):
    step = _random_step(seed)
    coarse, fine = _errors(*step, 1e-2), _errors(*step, 1e-3)
    bad = {k: (coarse[k], fine[k]) for k in coarse if coarse[k] > 1e-8 and fine[k] > 0.03 * coarse[k] + 1e-9}
    assert not bad
