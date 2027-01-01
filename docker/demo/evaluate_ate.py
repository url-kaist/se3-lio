"""ATE of a TUM trajectory against the Leica prism positions of NTU VIRAL.

evo    the paper's toolkit: nearest stamps within 0.01 s (evo_ape default), rigid alignment,
       IMU position compared directly with the prism position
raw    the same comparison with the ground truth interpolated at the scan stamps
prism  as raw, after moving the estimate to the prism with the estimated attitude (the
       official evaluation of the dataset); this is the real position error
lever  ATE between the estimated IMU and prism paths: what the lever arm alone costs

usage: python3 evaluate_ate.py <trajectory.tum> <leica.csv>
"""
import json
import sys

import numpy as np
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from rosbags.highlevel import AnyReader

PRISM = np.array([-0.293656, -0.012288, -0.273095])     # in the IMU frame, from the dataset
MAX_GAP = 0.2                                           # s, longest ground-truth gap bridged


def count_scans(bag, topic="/os1_cloud_node1/points"):
    """Number of LiDAR scans in the bag."""
    with AnyReader([bag]) as reader:
        return sum(c.msgcount for c in reader.connections if c.topic == topic)


def rotate(quat, vec):
    """Rotate vec by quaternions given as x y z w."""
    xyz, w = quat[:, :3], quat[:, 3:]
    cross = 2 * np.cross(xyz, vec)
    return vec + w * cross + np.cross(xyz, cross)


def rmse(src, dst):
    """RMSE after the best rigid alignment of src to dst."""
    a, b = src - src.mean(0), dst - dst.mean(0)
    u, _, vt = np.linalg.svd(b.T @ a)
    flip = np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vt))])
    return float(np.sqrt((((a @ (u @ flip @ vt).T) - b) ** 2).sum(1).mean()))


def evaluate(tum, truth):
    """Return the ATE values and counts as a dict."""
    est = np.loadtxt(tum)
    ref = np.loadtxt(truth, delimiter=",", skiprows=1)
    stamps = ref[:, 2] * 1e-9
    wxyz = np.tile([1.0, 0.0, 0.0, 0.0], (len(ref), 1))     # the Leica measures no attitude
    pair = sync.associate_trajectories(
        PoseTrajectory3D(ref[:, 3:6], wxyz, stamps),
        PoseTrajectory3D(est[:, 1:4], est[:, [7, 4, 5, 6]], est[:, 0]), max_diff=0.01)
    pair[1].align(pair[0])
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data(pair)
    time = est[:, 0]
    after = np.clip(np.searchsorted(stamps, time), 1, len(stamps) - 1)
    keep = ((time >= stamps[0]) & (time <= stamps[-1])
            & (stamps[after] - stamps[after - 1] < MAX_GAP))
    position = est[keep, 1:4]
    prism = position + rotate(est[keep, 4:8], PRISM)
    leica = np.stack([np.interp(time[keep], stamps, ref[:, k]) for k in (3, 4, 5)], axis=1)
    return {"poses": len(est), "pairs": int(keep.sum()), "evo_pairs": pair[0].num_poses,
            "evo": float(ape.get_statistic(metrics.StatisticsType.rmse)),
            "raw": rmse(position, leica), "prism": rmse(prism, leica),
            "lever": rmse(position, prism)}


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    print(json.dumps(evaluate(sys.argv[1], sys.argv[2]), indent=1))
