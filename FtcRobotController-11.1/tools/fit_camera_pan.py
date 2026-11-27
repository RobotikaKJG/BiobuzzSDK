#!/usr/bin/env python3
"""Estimate camera pitch/roll from stationary AprilTag rows at several turret angles.

Usage:
    python3 tools/fit_camera_pan.py left=left.jsonl centre=centre.jsonl right=right.jsonl \
        --output pan-fit.json

Requires NumPy. Each input is a JSONL recording of Limelight GET /results on
pipeline 3, with Red audience tags 34-37. Record at least ten fresh frames at each
of three or more distinct turret positions, preferably spanning about 30 degrees.
Only the tag-centre translations are used; individual tag rotations are ignored.
The actual change in row direction, rather than the commanded angle, determines
coverage. Do not move the robot or goal while collecting the recordings.

A vertical turret axis keeps world-up constant in camera coordinates during a
pan. Equal-height tag centres therefore lie on one plane. Its normal gives
pitch and optical roll; pan-angle calibration and camera horizontal offsets are
not needed. The row must remain above the lens. Positive optical roll means clockwise camera rotation about its viewing axis,
seen looking forward from the camera.

The output is a diagnostic, never a robot configuration or automatic confirmation.
Unmodeled camera/pose errors can bias even a fit that passes these collection
checks. Validate the result against physical measurements before using it.
"""

import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path

import numpy as np

MIN_POSITIONS = 3
MIN_FRAMES = 10
MIN_TAGS = 3
MIN_ROW_ANGLE_DEG = 15.0
MIN_SECOND_AXIS_M = 0.015
MIN_SINGULAR_RATIO = 0.05
MAX_RESIDUAL_M = 0.015
MAX_ANGLE_UNCERTAINTY_DEG = 5.0
FRAME_BLOCK_LENGTH = 5


def read_group(path):
    """Read fresh valid frames without changing the camera or input file."""
    frames = []
    seen = set()
    for line_number, line in enumerate(Path(path).read_text().splitlines(), 1):
        if not line.strip():
            continue
        try:
            frame = json.loads(line)
        except json.JSONDecodeError as error:
            raise ValueError(f"{path}:{line_number}: invalid JSON") from error
        if frame.get("pID") != 3 or frame.get("v") != 1:
            continue
        stamp = frame.get("ts")
        if stamp is None or stamp in seen:
            continue
        seen.add(stamp)
        points = {}
        for tag in frame.get("Fiducial", []):
            tag_id = tag.get("fID", -1)
            pose = tag.get("t6t_cs", [])
            if tag_id not in (34, 35, 36, 37) or len(pose) < 3:
                continue
            try:
                point = np.asarray(pose[:3], dtype=float)
            except (TypeError, ValueError):
                continue
            if np.all(np.isfinite(point)) and point[2] > 0:
                points[int(tag_id)] = point
        if len(points) >= 2:
            frames.append(points)
    return frames


def median_points(frames):
    """Reduce frame noise while keeping each tag and pan position separate."""
    tags = sorted({tag for frame in frames for tag in frame})
    return {tag: np.median([frame[tag] for frame in frames if tag in frame], axis=0)
            for tag in tags}


def _plane(points):
    centre = np.mean(points, axis=0)
    _, singular_values, vectors = np.linalg.svd(points - centre, full_matrices=False)
    normal = vectors[-1]
    # All target centres are above the lens, selecting the upward normal.
    if normal @ centre < 0:
        normal = -normal
    return normal, float(normal @ centre), singular_values


def _angles(normal):
    pitch = math.degrees(math.asin(float(np.clip(normal[2], -1, 1))))
    roll = math.degrees(math.atan2(-normal[0], -normal[1]))
    return pitch, roll


def _row_normal(points, group_ids, reference):
    # Removing each row's mean makes this check insensitive to translations
    # and uniform distance scaling within a pan position.
    rows = []
    for group in np.unique(group_ids):
        group_points = points[group_ids == group]
        rows.extend(group_points - np.mean(group_points, axis=0))
    _, singular_values, vectors = np.linalg.svd(np.asarray(rows), full_matrices=False)
    normal = vectors[-1]
    if normal @ reference < 0:
        normal = -normal
    return normal, singular_values


def _robust_plane(points, group_ids):
    rng = np.random.default_rng(117)
    best = None
    for _ in range(500):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        size = np.linalg.norm(normal)
        if size < 0.0001:
            continue
        normal /= size
        errors = np.abs((points - a) @ normal)
        mask = errors <= MAX_RESIDUAL_M
        # A fit cannot silently discard an entire pan position.
        if any(np.count_nonzero(mask[group_ids == group]) < 2
               for group in np.unique(group_ids)):
            continue
        score = (int(np.count_nonzero(mask)), -float(np.sum(np.minimum(errors, MAX_RESIDUAL_M))))
        if best is None or score > best[0]:
            best = score, mask
    mask = best[1] if best else np.ones(len(points), dtype=bool)
    normal, height, singular_values = _plane(points[mask])
    return normal, height, singular_values, mask


def _intervals(samples, reference_angles):
    if not samples:
        return []
    values = np.asarray(samples).copy()
    # Keep roll intervals continuous if the camera is near 180 degrees.
    values[:, 1] = reference_angles[1] + (values[:, 1] - reference_angles[1] + 180) % 360 - 180
    return np.quantile(values, [0.025, 0.975], axis=0).T.tolist()


def fit(groups, bootstraps=500):
    """Return diagnostics from {pan_name: [{tag_id: camera_xyz_metres}, ...]}."""
    if bootstraps < 100:
        raise ValueError("Use at least 100 bootstrap resamples")
    active = {name: frames for name, frames in groups.items() if frames}
    summaries = {name: median_points(frames) for name, frames in active.items()}
    points, group_ids, row_directions = [], [], []
    for group, summary in enumerate(summaries.values()):
        for point in summary.values():
            points.append(point)
            group_ids.append(group)
        tags = sorted(summary)
        if len(tags) >= 2:
            direction = summary[tags[-1]] - summary[tags[0]]
            length = np.linalg.norm(direction)
            if length > 0:
                row_directions.append(direction / length)
    reasons = []
    if len(active) < MIN_POSITIONS:
        reasons.append("Need at least three distinct pan positions for a useful uncertainty/coverage check.")
    if any(len(frames) < MIN_FRAMES for frames in groups.values()):
        reasons.append("Need at least ten fresh valid frames per pan position.")
    if any(len(summary) < MIN_TAGS for summary in summaries.values()):
        reasons.append("Need at least three relevant tags at each pan position.")
    if len(points) < 6:
        return {"usable": False, "reasons": reasons + ["Too few observations."]}

    points = np.asarray(points)
    group_ids = np.asarray(group_ids)
    normal, height, singular_values, mask = _robust_plane(points, group_ids)
    pitch, roll = _angles(normal)
    row_normal, _ = _row_normal(points[mask], group_ids[mask], normal)
    row_pitch, row_roll = _angles(row_normal)
    disagreement = math.degrees(math.acos(float(np.clip(normal @ row_normal, -1, 1))))
    if disagreement > MAX_ANGLE_UNCERTAINTY_DEG:
        reasons.append("Global plane and per-position row-direction normals disagree by more than 5 degrees.")
    row_angle = max((math.degrees(math.acos(float(np.clip(abs(a @ b), -1, 1))))
                     for a, b in itertools.combinations(row_directions, 2)), default=0)
    second_axis_sd = float(singular_values[1] / math.sqrt(np.count_nonzero(mask)))
    ratio = float(singular_values[1] / singular_values[0]) if singular_values[0] > 0 else 0
    residuals = np.abs(points @ normal - height)
    rms = float(np.sqrt(np.mean(residuals[mask] ** 2)))
    if row_angle < MIN_ROW_ANGLE_DEG:
        reasons.append("Pan coverage is too small: tag-row direction should change by at least 15 degrees.")
    if second_axis_sd < MIN_SECOND_AXIS_M or ratio < MIN_SINGULAR_RATIO:
        reasons.append("Point cloud is nearly collinear; pitch is poorly constrained.")
    if rms > MAX_RESIDUAL_M:
        reasons.append("Equal-height plane residual is too large.")
    if np.count_nonzero(mask) < 0.75 * len(mask):
        reasons.append("Too many inconsistent tag-centre estimates.")
    if not 0 < pitch < 85:
        reasons.append("Fitted normal does not describe the expected upward-looking camera.")

    rng = np.random.default_rng(118)
    samples, hierarchical, row_samples = [], [], []
    hierarchical_covered = []
    hierarchical_low_coverage = 0
    names = list(active)

    def frame_blocks(frames):
        length = min(FRAME_BLOCK_LENGTH, len(frames))
        starts = rng.integers(0, len(frames), math.ceil(len(frames) / length))
        return [frames[(int(start) + offset) % len(frames)]
                for start in starts for offset in range(length)][:len(frames)]

    for _ in range(bootstraps):
        bootstrap_points, bootstrap_groups = [], []
        for group, frames in enumerate(active.values()):
            for point in median_points(frame_blocks(frames)).values():
                bootstrap_points.append(point)
                bootstrap_groups.append(group)
        bootstrap_points = np.asarray(bootstrap_points)
        bootstrap_normal, _, _ = _plane(bootstrap_points)
        samples.append(_angles(bootstrap_normal))
        row_samples.append(_angles(_row_normal(bootstrap_points, np.asarray(bootstrap_groups), bootstrap_normal)[0]))
        chosen = rng.integers(0, len(names), len(names))
        if len(set(chosen)) >= 2:
            hierarchical_points = []
            sampled_directions = []
            for group in chosen:
                summary = median_points(frame_blocks(active[names[int(group)]]))
                hierarchical_points.extend(summary.values())
                tags = sorted(summary)
                direction = summary[tags[-1]] - summary[tags[0]]
                length = np.linalg.norm(direction)
                if length > 0:
                    sampled_directions.append(direction / length)
            candidate, _, values = _plane(np.asarray(hierarchical_points))
            if values[1] > 0.0001:
                candidate_angles = _angles(candidate)
                hierarchical.append(candidate_angles)
                sampled_angle = max((math.degrees(math.acos(float(np.clip(abs(a @ b), -1, 1))))
                                     for a, b in itertools.combinations(sampled_directions, 2)), default=0)
                covered = (sampled_angle >= MIN_ROW_ANGLE_DEG
                           and values[1] / math.sqrt(len(hierarchical_points)) >= MIN_SECOND_AXIS_M
                           and values[1] / values[0] >= MIN_SINGULAR_RATIO)
                if covered:
                    hierarchical_covered.append(candidate_angles)
                else:
                    hierarchical_low_coverage += 1

    intervals = _intervals(samples, (pitch, roll))
    hierarchical_intervals = _intervals(hierarchical, (pitch, roll))
    row_intervals = _intervals(row_samples, (row_pitch, row_roll))
    covered_intervals = _intervals(hierarchical_covered, (pitch, roll))
    leave_one_out = []
    for group, name in enumerate(summaries):
        keep = group_ids != group
        if np.count_nonzero(keep) >= 6:
            candidate, _, _ = _plane(points[keep])
            candidate_pitch, candidate_roll = _angles(candidate)
            leave_one_out.append({"omitted_position": name, "pitch_deg": candidate_pitch, "roll_deg": candidate_roll})
    if hierarchical_intervals and hierarchical_intervals[0][1] - hierarchical_intervals[0][0] > MAX_ANGLE_UNCERTAINTY_DEG:
        reasons.append("Hierarchical bootstrap pitch uncertainty exceeds 5 degrees.")
    if intervals[0][1] - intervals[0][0] > MAX_ANGLE_UNCERTAINTY_DEG:
        reasons.append("Bootstrap pitch uncertainty exceeds 5 degrees.")
    if leave_one_out and max(item["pitch_deg"] for item in leave_one_out) - min(item["pitch_deg"] for item in leave_one_out) > MAX_ANGLE_UNCERTAINTY_DEG:
        reasons.append("Pitch changes by more than 5 degrees when one pan position is omitted.")

    return {
        "usable": not reasons,
        "reasons": reasons,
        "pitch_deg_diagnostic": pitch,
        "roll_deg_diagnostic": roll,
        "row_direction_pitch_deg_diagnostic": row_pitch,
        "row_direction_roll_deg_diagnostic": row_roll,
        "row_direction_up_normal_camera_xyz": row_normal.tolist(),
        "normal_crosscheck_disagreement_deg": disagreement,
        "row_direction_bootstrap_95_percent_pitch_interval_deg": row_intervals[0],
        "row_direction_bootstrap_95_percent_roll_interval_deg": row_intervals[1],
        "up_normal_camera_xyz": normal.tolist(),
        "tag_row_height_above_lens_m": height,
        "plane_rms_m": rms,
        "maximum_row_direction_change_deg": row_angle,
        "second_axis_standard_deviation_m": second_axis_sd,
        "second_to_first_singular_ratio": ratio,
        "median_point_inliers": int(np.count_nonzero(mask)),
        "median_point_count": len(mask),
        "fresh_frames_per_position": {name: len(frames) for name, frames in groups.items()},
        "bootstrap_95_percent_pitch_interval_deg": intervals[0],
        "bootstrap_95_percent_roll_interval_deg": intervals[1],
        "hierarchical_bootstrap_95_percent_pitch_interval_deg": hierarchical_intervals[0] if hierarchical_intervals else [],
        "hierarchical_bootstrap_95_percent_roll_interval_deg": hierarchical_intervals[1] if hierarchical_intervals else [],
        "hierarchical_valid_resamples": len(hierarchical),
        "hierarchical_insufficient_coverage_resamples": hierarchical_low_coverage,
        "hierarchical_well_covered_pitch_interval_deg_explanatory_only": covered_intervals[0] if covered_intervals else [],
        "requested_bootstrap_resamples": bootstraps,
        "frame_block_length": FRAME_BLOCK_LENGTH,
        "leave_one_position_out": leave_one_out,
        "limits": [
            "Assumes fixed camera pitch/roll, a vertical turret axis, stationary robot and goal, and equal-height tag centres above the lens.",
            "Stratified bootstrap resamples full frames in contiguous five-frame blocks within each pan. Hierarchical bootstrap also resamples positions, excluding single-position degeneracies. Pose resampling can lose angular coverage; its full interval remains part of the usability check. The coverage-filtered interval is explanatory only. Both can understate systematic camera/pose errors.",
            "The row-direction fit removes per-position translation and uniform scale. Its pitch/roll can still suffer systematic per-tag depth error; the reported row height requires calibrated distance scale.",
            "The usability thresholds are diagnostic collection criteria. No automatic calibration confirmation or configuration change is performed.",
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("positions", nargs="+", help="name=/path/to/frames.jsonl")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--bootstraps", type=int, default=500)
    args = parser.parse_args()
    groups = {}
    sources = []
    for item in args.positions:
        if "=" not in item:
            parser.error("Each position must use name=/path/to/frames.jsonl")
        name, source = item.split("=", 1)
        if not name or name in groups:
            parser.error("Each position needs a unique nonempty name")
        source = Path(source)
        if args.output and (args.output.resolve() == source.resolve()
                            or (args.output.exists() and args.output.samefile(source))):
            parser.error("Output must not overwrite an input recording")
        groups[name] = read_group(source)
        digest = hashlib.sha256()
        with source.open("rb") as recording:
            for chunk in iter(lambda: recording.read(1024 * 1024), b""):
                digest.update(chunk)
        sources.append({"position": name, "path": str(source),
                        "sha256": digest.hexdigest(), "byte_count": source.stat().st_size})
    result = fit(groups, args.bootstraps)
    result["input_recordings"] = sources
    rendered = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(rendered)
    print(rendered, end="")


if __name__ == "__main__":
    main()
