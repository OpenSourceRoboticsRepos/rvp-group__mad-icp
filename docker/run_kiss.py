"""KISS-ICP baseline with its default parameters; writes KITTI poses in the frame of the ground truth."""
import argparse
import time
from pathlib import Path

import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from mad_icp.apps.utils.kitti_reader import KittiReader
from mad_icp.apps.utils.point_cloud2 import read_point_cloud
from mad_icp.configurations.datasets.dataset_configurations import DatasetConfiguration_lut
from natsort import natsorted
from rosbags.highlevel import AnyReader


def bag_scans(folder, conf):
    with AnyReader(natsorted(folder.glob("*.bag"))) as reader:
        connections = [c for c in reader.connections if c.topic == conf["rosbag_topic"]]
        for connection, _, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            yield read_point_cloud(message, min_range=0.0, max_range=1000.0)[0]


def kitti_scans(folder, conf):
    reader = KittiReader(folder, 0.0, 1000.0, apply_correction=True, sensor_hz=conf["sensor_hz"])
    for index in range(len(reader)):
        yield reader[index][1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("dataset")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    conf = DatasetConfiguration_lut[args.dataset]
    config = KISSConfig()
    config.data.deskew = False
    config.data.min_range, config.data.max_range = conf["min_range"], conf["max_range"]
    config.mapping.voxel_size = conf["max_range"] / 100.0
    odometry = KissICP(config)
    base = np.array(conf["lidar_to_base"], dtype=float)
    base_inv = np.linalg.inv(base)
    poses = []
    scans = kitti_scans if args.dataset == "kitti" else bag_scans
    for points in scans(args.data, conf):
        start = time.perf_counter()
        odometry.register_frame(np.asarray(points, dtype=np.float64), np.zeros(len(points)))
        print("Time for odometry estimation [ms]: ", 1000 * (time.perf_counter() - start))
        pose = odometry.poses[-1] if hasattr(odometry, "poses") else odometry.last_pose
        poses.append((base @ pose @ base_inv)[:3].ravel())
    np.savetxt(args.output, np.array(poses), fmt="%.12f")


if __name__ == "__main__":
    main()
