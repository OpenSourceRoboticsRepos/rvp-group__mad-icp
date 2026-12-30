"""Plumbing check without data: a simulated 32-beam LiDAR moves through a closed room."""
import sys

import numpy as np
from mad_icp.src.pybind.pypeline import Pipeline, VectorEigen3d

HALF_SIZE = np.array([12.0, 8.0, 2.5])
PILLARS = np.array([[4.0, 3.0], [-5.0, -2.0], [1.0, -5.0]])


def rays(beams=32, columns=720):
    elevation = np.radians(np.linspace(-35, 35, beams))
    azimuth = np.linspace(-np.pi, np.pi, columns, endpoint=False)
    el, az = np.meshgrid(elevation, azimuth, indexing="ij")
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)


def scan(directions, rotation, position, rng):
    world = directions @ rotation.T
    world = np.where(np.abs(world) < 1e-9, 1e-9, world)
    distance = np.min((np.sign(world) * HALF_SIZE - position) / world, axis=1)
    for center in PILLARS:  # vertical cylinders, radius 0.5 m
        offset = position[:2] - center
        a = np.sum(world[:, :2] ** 2, axis=1)
        b = world[:, :2] @ offset
        root = b ** 2 - a * (offset @ offset - 0.25)
        hit = np.where(root > 0, (-b - np.sqrt(np.maximum(root, 0))) / a, np.inf)
        distance = np.where((hit > 0) & (hit < distance), hit, distance)
    return directions * (distance + rng.normal(0, 0.01, len(distance)))[:, None]


def main():
    rng = np.random.default_rng(0)
    directions = rays()
    pipeline = Pipeline(10.0, False, 0.2, 0.1, 0.8, 0.1, 0.02, 4, 2, False)
    first, errors = None, []
    for k in range(100):
        angle = 0.02 * k
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        truth = np.eye(4)
        truth[:3, :3] = rotation
        truth[:3, 3] = [-3 + 0.05 * k, 1.0 * np.sin(0.03 * k), 0.1]
        first = truth if first is None else first
        pipeline.compute(0.1 * k, VectorEigen3d(scan(directions, rotation, truth[:3, 3], rng)))
        error = np.linalg.inv(np.linalg.inv(first) @ truth) @ pipeline.currentPose()
        errors.append(np.linalg.norm(error[:3, 3]))
    worst = float(np.max(errors))  # NaN if any pose is invalid, which then fails
    ok = worst < 0.10
    print(f"[self-check] 100 synthetic scans, max position error {worst:.4f} m (limit 0.10 m)")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'} (synthetic self-check only; mount /data for the paper's sequences)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
