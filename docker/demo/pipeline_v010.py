"""Command line of se3-lio 0.1.0 with a reader that does not keep the whole bag in memory.

Release 0.1.0 converts every scan before it starts, which needs more than 6 GB for the
2048 x 16 scans of spms_01. This wrapper replaces only that list: the conversion, the
odometry and the command line are those of the installed package, and the rule that pairs
scans with IMU messages is the one of se3_lio.datasets.rosbag.synchronize (0.1.0).
"""
import collections
import pathlib

import numpy as np
from rosbags.highlevel import AnyReader
from se3_lio.datasets import ros1bag
from se3_lio.datasets.rosbag import Frame
from se3_lio.tools import cmd


class StreamingBag:
    """Same frames as Ros1BagDataset, produced one at a time."""

    def __init__(self, bag_path, imu_topic, lidar_topic, min_range, max_frames=None):
        if max_frames:
            raise ValueError("this reader is for complete sequences")
        self.bag, self.min_range = pathlib.Path(bag_path), min_range
        self.imu_topic, self.lidar_topic = imu_topic, lidar_topic

    def __len__(self):
        with AnyReader([self.bag]) as reader:
            return sum(c.msgcount for c in reader.connections if c.topic == self.lidar_topic)

    def _messages(self):
        """Yield ('imu', row) and ('scan', (stamp, points, offsets)) in bag order."""
        with AnyReader([self.bag]) as reader:
            conns = [c for c in reader.connections if c.topic in (self.imu_topic, self.lidar_topic)]
            for conn, _, raw in reader.messages(connections=conns):
                msg = reader.deserialize(raw, conn.msgtype)
                stamp = ros1bag._stamp(msg.header)
                if conn.topic == self.imu_topic:
                    acc, gyr = msg.linear_acceleration, msg.angular_velocity
                    yield "imu", (stamp, acc.x, acc.y, acc.z, gyr.x, gyr.y, gyr.z)
                else:
                    yield "scan", (stamp, *ros1bag._convert_ouster(msg, self.min_range))

    def __iter__(self):
        imus, scans, last = collections.deque(), collections.deque(), -np.inf
        for kind, item in self._messages():
            if kind == "imu":
                imus.append(item)
                last = item[0]
            elif item[2].size:
                scans.append(item)
            # A scan is ready once the IMU has reached its last point.
            while scans and last >= scans[0][0] + scans[0][2][-1]:
                stamp, points, offsets = scans.popleft()
                end, block = stamp + offsets[-1], []
                while imus and imus[0][0] < end:
                    block.append(imus.popleft())
                if block:
                    yield Frame(points=points, point_times=offsets,
                                imu=np.array(block, dtype=np.float64), stamp=stamp)


if __name__ == "__main__":
    cmd.Ros1BagDataset = StreamingBag
    cmd.run()
