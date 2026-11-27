#!/usr/bin/env python3
"""Reproduce a local turret servo mapping from stationary AprilTag-row recordings.

Example:
    python3 tools/fit_turret_pan.py --commands docs/calibration/turret-pan-commands.csv \
        left=left.jsonl centre=centre.jsonl right=right.jsonl --output mapping.json

Requires NumPy and fit_camera_pan.py in the same directory. Recordings use the
same pipeline-3 Red audience JSONL format as that tool. The commands CSV needs
camera_timestamp and servo columns; if event is present, only step rows are used.
Each recording is matched to the last step before its first camera timestamp.
A changed command during a recording is rejected. All files must use the same
Limelight boot clock.

The angle between horizontal tag-row directions measures turret yaw without
assuming camera pitch or roll. Signed fitting estimates the yaw axis from the
rows; a separate pairwise-magnitude fit does not use that axis. The conversion
to turretServoTravel assumes the supplied gear ratio (default 20/13).

This is a local diagnostic, never an automatic calibration change. It establishes
neither robot-forward zero nor full travel, stops, speed or firing readiness.
"""

import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path

import numpy as np

from fit_camera_pan import median_points, read_group


def row_direction(frames, method):
    points = median_points(frames)
    tags = sorted(points)
    if len(tags) < 3:
        raise ValueError("Each pan position needs at least three relevant tags")
    if method == "outer":
        direction = points[tags[-1]] - points[tags[0]]
    else:
        coordinates = np.array([(-6.5, -2.75, 2.75, 6.5)[tag - 34] for tag in tags])
        coordinates -= coordinates.mean()
        direction = coordinates @ np.array([points[tag] for tag in tags]) / (coordinates @ coordinates)
    length = np.linalg.norm(direction)
    if length < 0.001:
        raise ValueError("Tag-row direction is degenerate")
    return direction / length


def solve(directions, positions, gear_ratio):
    _, _, vectors = np.linalg.svd(np.asarray(directions), full_matrices=True)
    axis = vectors[-1]
    # The independently confirmed camera looks upward, choosing positive yaw.
    if axis[2] < 0:
        axis = -axis
    reference = directions[0]
    angles = np.array([-math.degrees(math.atan2(axis @ np.cross(reference, direction),
                                              float(np.clip(reference @ direction, -1, 1))))
                       for direction in directions])
    centred = positions - positions.mean()
    slope = float(centred @ angles / (centred @ centred))
    intercept = float(angles.mean() - slope * positions.mean())
    residuals = angles - (slope * positions + intercept)
    variance = float(np.sum((angles - angles.mean()) ** 2))
    return {
        "degrees_per_servo_position": slope,
        "servo_travel_deg_assuming_gear_ratio": slope / gear_ratio,
        "angles_deg_arbitrary_reference": angles.tolist(),
        "up_axis_camera_xyz": axis.tolist(),
        "residuals_deg": residuals.tolist(),
        "rms_residual_deg": float(np.sqrt(np.mean(residuals ** 2))),
        "maximum_residual_deg": float(np.max(np.abs(residuals))),
        "r_squared": 1 - float(residuals @ residuals) / variance if variance > 0 else None,
    }


def fit(groups, positions, gear_ratio=20 / 13, bootstraps=1000):
    names = list(groups)
    values = np.array([positions[name] for name in names], dtype=float)
    if len(names) < 3 or len(set(values)) < 3:
        raise ValueError("Need at least three distinct servo positions")
    if not np.all(np.isfinite(values)) or np.any(values < 0) or np.any(values > 1):
        raise ValueError("Servo positions must be finite values from zero to one")
    if not math.isfinite(gear_ratio) or gear_ratio <= 0 or bootstraps < 100:
        raise ValueError("Use a positive gear ratio and at least 100 bootstrap resamples")
    if any(len(frames) < 10 for frames in groups.values()):
        raise ValueError("Each pan position needs at least ten fresh valid frames")
    rng = np.random.default_rng(119)

    def frame_blocks(frames):
        length = min(5, len(frames))
        starts = rng.integers(0, len(frames), math.ceil(len(frames) / length))
        return [frames[(int(start) + offset) % len(frames)]
                for start in starts for offset in range(length)][:len(frames)]

    report = {
        "diagnostic_only": True,
        "gear_ratio": gear_ratio,
        "tested_servo_interval": [float(min(values)), float(max(values))],
        "servo_positions": dict(zip(names, values.tolist())),
        "fresh_frames_per_position": {name: len(frames) for name, frames in groups.items()},
        "frame_block_length": 5,
        "requested_bootstrap_resamples": bootstraps,
        "methods": {},
        "limits": [
            "Assumes a stationary rigid goal with a horizontal tag row, a stationary chassis and a vertical turret axis.",
            "Only the sampled servo interval is characterized; linearity outside it is unvalidated.",
            "This fit does not establish physical forward zero, safe stops, full travel, response timing or shooting accuracy.",
            "Frame bootstrap understates systematic pose/depth errors; compare both row-direction methods and leave-one-position-out results.",
            "Servo-travel conversion assumes the supplied gear-ratio factor is correct. A negative signed slope indicates reversed direction.",
        ],
    }
    for method in ("least_squares", "outer"):
        directions = [row_direction(groups[name], method) for name in names]
        result = solve(directions, values, gear_ratio)
        slopes = [solve([row_direction(frame_blocks(groups[name]), method) for name in names],
                        values, gear_ratio)["degrees_per_servo_position"] for _ in range(bootstraps)]
        interval = np.quantile(slopes, [0.025, 0.975])
        result["bootstrap_95_percent_degrees_per_servo_position"] = interval.tolist()
        result["bootstrap_95_percent_servo_travel_deg"] = (interval / gear_ratio).tolist()
        result["leave_one_position_out"] = []
        for omitted, name in enumerate(names):
            keep = [index for index in range(len(names)) if index != omitted]
            subset = solve([directions[index] for index in keep], values[keep], gear_ratio)
            result["leave_one_position_out"].append({
                "omitted_position": name,
                "degrees_per_servo_position": subset["degrees_per_servo_position"],
                "servo_travel_deg": subset["servo_travel_deg_assuming_gear_ratio"],
            })
        report["methods"][method] = result
        if method == "least_squares":
            deltas, angles = [], []
            for first, second in itertools.combinations(range(len(names)), 2):
                deltas.append(abs(values[second] - values[first]))
                angles.append(math.degrees(math.acos(float(np.clip(directions[first] @ directions[second], -1, 1)))))
            deltas, angles = np.array(deltas), np.array(angles)
            slope = float(deltas @ angles / (deltas @ deltas))
            report["pitch_independent_pairwise_check"] = {
                "degrees_per_servo_position": slope,
                "servo_travel_deg_assuming_gear_ratio": slope / gear_ratio,
                "pairwise_rms_residual_deg": float(np.sqrt(np.mean((angles - slope * deltas) ** 2))),
                "pair_count": len(deltas),
                "method": "acos(dot(unitrow_i, unitrow_j)) versus absolute servo delta; no fitted camera axis, pitch or roll",
            }
    return report


def command_rows(path):
    """Read motion-log steps using the Limelight clock shared by the recordings."""
    commands = []
    with Path(path).open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row.get("event", "step") != "step":
                continue
            try:
                stamp = float(row.get("camera_timestamp", row.get("camera_timestamp_ms")))
                servo = float(row.get("servo", row.get("servo_position")))
            except (ValueError, TypeError):
                continue
            if math.isfinite(stamp) and math.isfinite(servo) and 0 <= servo <= 1:
                commands.append((stamp, servo))
    if not commands:
        raise ValueError("Command log has no valid camera_timestamp/servo steps")
    return sorted(commands)


def match_command(path, commands):
    stamps = []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        frame = json.loads(line)
        if frame.get("pID") == 3 and frame.get("v") == 1:
            stamp = frame.get("ts")
            if isinstance(stamp, (int, float)) and math.isfinite(stamp):
                stamps.append(float(stamp))
    if not stamps:
        raise ValueError(f"{path}: no valid camera timestamps")
    first, last = min(stamps), max(stamps)
    prior = [(stamp, servo) for stamp, servo in commands if stamp <= first]
    if not prior:
        raise ValueError(f"{path}: no command preceding the recording")
    stamp, servo = prior[-1]
    if any(first < time <= last and position != servo for time, position in commands):
        raise ValueError(f"{path}: servo command changed during the recording")
    return {"camera_start_timestamp_ms": first, "camera_end_timestamp_ms": last,
                   "last_step_camera_timestamp_ms": stamp, "servo_position": servo}


def provenance(path):
    source = Path(path)
    digest = hashlib.sha256()
    with source.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return {"path": str(source), "sha256": digest.hexdigest(), "byte_count": source.stat().st_size}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--commands", type=Path, required=True)
    parser.add_argument("positions", nargs="+", help="name=/path/to/frames.jsonl")
    parser.add_argument("--gear-ratio", type=float, default=20 / 13)
    parser.add_argument("--bootstraps", type=int, default=1000)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    steps = command_rows(args.commands)
    groups, positions, recordings = {}, {}, []
    sources = [args.commands]
    for item in args.positions:
        if "=" not in item:
            parser.error("Each position must use name=/path/to/frames.jsonl")
        name, path = item.split("=", 1)
        if not name or name in groups:
            parser.error("Each position needs a unique nonempty name")
        source = Path(path)
        sources.append(source)
        match = match_command(source, steps)
        groups[name] = read_group(source)
        positions[name] = match["servo_position"]
        recordings.append(dict(provenance(source), position=name, **match))
    if args.output and any(args.output.resolve() == source.resolve()
                           or (args.output.exists() and args.output.samefile(source)) for source in sources):
        parser.error("Output must not overwrite an input recording or command log")
    result = fit(groups, positions, args.gear_ratio, args.bootstraps)
    result["commands_source"] = dict(provenance(args.commands), step_count=len(steps))
    result["input_recordings"] = recordings
    rendered = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(rendered)
    print(rendered, end="")


if __name__ == "__main__":
    main()
