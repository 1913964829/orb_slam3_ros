#!/usr/bin/env python3
import argparse
import bisect
import json
import math
from pathlib import Path

import numpy as np


def load_trajectory(path):
    entries = []
    for raw_line in Path(path).read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        values = [float(value) for value in line.split()]
        if len(values) >= 8:
            entries.append((values[0], np.asarray(values[1:8])))
    entries.sort(key=lambda entry: entry[0])
    return entries


def quaternion_matrix(qx, qy, qz, qw):
    quaternion = np.asarray([qw, qx, qy, qz], dtype=float)
    norm = np.dot(quaternion, quaternion)
    if norm < np.finfo(float).eps:
        return np.eye(3)
    quaternion *= math.sqrt(2.0 / norm)
    outer = np.outer(quaternion, quaternion)
    return np.asarray(
        [
            [
                1.0 - outer[2, 2] - outer[3, 3],
                outer[1, 2] - outer[3, 0],
                outer[1, 3] + outer[2, 0],
            ],
            [
                outer[1, 2] + outer[3, 0],
                1.0 - outer[1, 1] - outer[3, 3],
                outer[2, 3] - outer[1, 0],
            ],
            [
                outer[1, 3] - outer[2, 0],
                outer[2, 3] + outer[1, 0],
                1.0 - outer[1, 1] - outer[2, 2],
            ],
        ]
    )


def pose_matrix(values):
    matrix = np.eye(4)
    matrix[:3, :3] = quaternion_matrix(
        values[3], values[4], values[5], values[6]
    )
    matrix[:3, 3] = values[:3]
    return matrix


def associate(reference, estimate, max_difference):
    reference_stamps = [entry[0] for entry in reference]
    matches = []
    used_reference = set()
    for estimate_index, (estimate_stamp, _) in enumerate(estimate):
        insertion = bisect.bisect_left(reference_stamps, estimate_stamp)
        candidates = []
        if insertion < len(reference):
            candidates.append(insertion)
        if insertion > 0:
            candidates.append(insertion - 1)
        candidates.sort(
            key=lambda index: abs(
                reference[index][0] - estimate_stamp
            )
        )
        for reference_index in candidates:
            if reference_index in used_reference:
                continue
            difference = abs(
                reference[reference_index][0] - estimate_stamp
            )
            if difference <= max_difference:
                used_reference.add(reference_index)
                matches.append((reference_index, estimate_index))
                break
    matches.sort(key=lambda pair: estimate[pair[1]][0])
    return matches


def rigid_alignment(source, target):
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    source_centered = source - source_mean
    target_centered = target - target_mean
    covariance = source_centered.T @ target_centered
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_mean - rotation @ source_mean
    return rotation, translation


def statistics(values):
    array = np.asarray(values, dtype=float)
    return {
        "rmse": float(np.sqrt(np.mean(array * array))),
        "mean": float(np.mean(array)),
        "median": float(np.median(array)),
        "std": float(np.std(array)),
        "min": float(np.min(array)),
        "max": float(np.max(array)),
        "p95": float(np.percentile(array, 95)),
    }


def rotation_angle_degrees(rotation):
    cosine = np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0)
    return math.degrees(math.acos(cosine))


def evaluate(reference, estimate, max_difference, rpe_delta):
    matches = associate(reference, estimate, max_difference)
    if len(matches) < 2:
        raise ValueError("Fewer than two associated poses")

    reference_positions = np.asarray(
        [reference[i][1][:3] for i, _ in matches]
    )
    estimate_positions = np.asarray(
        [estimate[j][1][:3] for _, j in matches]
    )
    rotation, translation = rigid_alignment(
        estimate_positions, reference_positions
    )
    aligned = (rotation @ estimate_positions.T).T + translation
    ate_errors = np.linalg.norm(aligned - reference_positions, axis=1)

    matched_stamps = [estimate[j][0] for _, j in matches]
    reference_poses = [
        pose_matrix(reference[i][1]) for i, _ in matches
    ]
    estimate_poses = [
        pose_matrix(estimate[j][1]) for _, j in matches
    ]
    rpe_translation = []
    rpe_rotation = []
    for index, stamp in enumerate(matched_stamps):
        target_stamp = stamp + rpe_delta
        next_index = bisect.bisect_left(matched_stamps, target_stamp)
        candidates = []
        if next_index < len(matched_stamps):
            candidates.append(next_index)
        if next_index > index + 1:
            candidates.append(next_index - 1)
        if not candidates:
            continue
        next_index = min(
            candidates,
            key=lambda candidate: abs(
                matched_stamps[candidate] - target_stamp
            ),
        )
        if next_index <= index:
            continue
        if abs(matched_stamps[next_index] - target_stamp) > 0.05:
            continue

        reference_relative = (
            np.linalg.inv(reference_poses[index])
            @ reference_poses[next_index]
        )
        estimate_relative = (
            np.linalg.inv(estimate_poses[index])
            @ estimate_poses[next_index]
        )
        error = np.linalg.inv(reference_relative) @ estimate_relative
        rpe_translation.append(float(np.linalg.norm(error[:3, 3])))
        rpe_rotation.append(rotation_angle_degrees(error[:3, :3]))

    if not rpe_translation:
        raise ValueError("No valid RPE pairs")

    return {
        "reference_poses": len(reference),
        "estimated_poses": len(estimate),
        "associated_poses": len(matches),
        "coverage": len(estimate) / max(len(reference), 1),
        "association_ratio": len(matches) / max(len(estimate), 1),
        "ate_translation_m": statistics(ate_errors),
        "rpe_delta_seconds": rpe_delta,
        "rpe_pairs": len(rpe_translation),
        "rpe_translation_m": statistics(rpe_translation),
        "rpe_rotation_deg": statistics(rpe_rotation),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("groundtruth")
    parser.add_argument("trajectory")
    parser.add_argument("output")
    parser.add_argument("--max-difference", type=float, default=0.02)
    parser.add_argument("--rpe-delta", type=float, default=1.0)
    args = parser.parse_args()

    result = evaluate(
        load_trajectory(args.groundtruth),
        load_trajectory(args.trajectory),
        args.max_difference,
        args.rpe_delta,
    )
    Path(args.output).write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, sort_keys=True))


if __name__ == "__main__":
    main()
