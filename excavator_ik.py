#!/usr/bin/env python3
"""Planar FK and analytical IK for Excavator. Calculates only; cannot move hardware."""

import argparse
import json
import math
from pathlib import Path

JOINTS = ("boom", "arm", "bucket")
DEFAULT_CONFIG = Path(__file__).with_name("excavator_geometry.json")


def load_config(path=DEFAULT_CONFIG):
    config = json.loads(Path(path).read_text())
    for joint in JOINTS:
        scale = config.get("joint_scales", {}).get(joint, 1.0)
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError(f"{joint}: angle scale must be positive and finite")
        length = config["lengths_m"][joint]
        if not math.isfinite(length) or length <= 0:
            raise ValueError(f"{joint}: length must be positive and finite")
        if config["signs"][joint] not in (-1, 1):
            raise ValueError(f"{joint}: sign must be +1 or -1")
        if not math.isfinite(config["offsets_deg"][joint]):
            raise ValueError(f"{joint}: non-finite offset")
        lower, upper = config["joint_limits_deg"][joint]
        if not (math.isfinite(lower) and math.isfinite(upper) and lower <= upper):
            raise ValueError(f"{joint}: invalid limits")
    return config


def check_angles(angles, config):
    """Reject unexpected readings; never clamp them into a plausible pose."""
    # Joint limit constraint (3 of 3): every angle used in FK must be inside its limits.
    for joint in JOINTS:
        value = angles[joint]
        lower, upper = config["joint_limits_deg"][joint]
        if not math.isfinite(value) or not lower - 1e-7 <= value <= upper + 1e-7:
            raise ValueError(
                f"{joint}={value} deg is outside [{lower}, {upper}]. "
                "Check the active publisher, machine calibration and sensor readings."
            )


def forward(angles, config):
    """Joint readings in degrees -> pivot and tooth coordinates in meters.

    theta1 = offset_boom + sign_boom*scale_boom*q_boom
    theta2 = theta1 + offset_arm + sign_arm*scale_arm*q_arm
    theta3 = theta2 + offset_bucket + sign_bucket*scale_bucket*q_bucket
    Each theta is the absolute direction of a straight pivot-to-pivot chord.
    """
    check_angles(angles, config)
    x = z = theta = 0.0
    points = {"A": [x, z]}
    headings = {}
    for joint, point in zip(JOINTS, ("B", "C", "D")):
        theta += math.radians(
            config["offsets_deg"][joint] + config["signs"][joint] * config.get("joint_scales", {}).get(joint, 1.0) * angles[joint]
        )
        scale = config.get("joint_scales", {}).get(joint, 1.0)
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError(f"{joint}: angle scale must be positive and finite")
        length = config["lengths_m"][joint]
        x += length * math.cos(theta)
        z += length * math.sin(theta)
        points[point] = [x, z]
        headings[joint] = math.degrees(theta)
    return {"x_m": x, "z_m": z, "points_m": points, "link_headings_deg": headings}


def _equivalent_readings(relative_angle, joint, config):
    """Return angle representations within this physical joint's limits."""
    # Joint limit constraint (2 of 3): convert a link angle back to a joint reading
    # (undo offset, sign and scale), try every 360-degree wrap, keep only readings
    # inside [lower, upper]. An empty list means this IK branch is rejected.
    offset = math.radians(config["offsets_deg"][joint])
    sign = config["signs"][joint]
    scale = config.get("joint_scales", {}).get(joint, 1.0)
    lower, upper = config["joint_limits_deg"][joint]
    base = math.degrees((relative_angle - offset) / (sign * scale))
    k_min = math.ceil((lower - base - 1e-8) / (360.0 / scale))
    k_max = math.floor((upper - base + 1e-8) / (360.0 / scale))
    return [base + (360.0 / scale) * k for k in range(k_min, k_max + 1)]


def inverse(x_m, z_m, bucket_deg, config, seed=None):
    """Find boom/arm readings for a target with a fixed bucket joint reading.

    The arm and fixed bucket form one equivalent vector:
        v = L2 + L3 * exp(i*beta), beta = bucket offset + sign*q_bucket.
    A two-link IK solution uses |v| and its angular offset. Both elbow branches
    are considered and filtered against physical joint limits. This is an
    endpoint calculation, not a trajectory, collision or torque check.
    """
    if not all(math.isfinite(v) for v in (x_m, z_m, bucket_deg)):
        raise ValueError("Target coordinates and bucket angle must be finite")
    # Joint limit constraint (1 of 3): the chosen bucket goal angle must be allowed.
    # The bucket angle is an input, not solved: fixing it removes the extra degree of
    # freedom (3 joints, 2 target coordinates).
    lower, upper = config["joint_limits_deg"]["bucket"]
    if not lower <= bucket_deg <= upper:
        raise ValueError(f"Bucket angle must be between {lower} and {upper} degrees")
    if seed is not None:
        check_angles(seed, config)

    # With the bucket fixed, arm + bucket become one rigid link of length |v| that
    # points gamma away from the arm line. Then it is a two-link problem.
    l1, l2, l3 = (config["lengths_m"][j] for j in JOINTS)
    beta = math.radians(config["offsets_deg"]["bucket"] + config["signs"]["bucket"] * config.get("joint_scales", {}).get("bucket", 1.0) * bucket_deg)
    vx, vz = l2 + l3 * math.cos(beta), l3 * math.sin(beta)
    effective_length = math.hypot(vx, vz)
    if effective_length < 1e-12:
        raise ValueError("Degenerate arm/bucket geometry")
    gamma = math.atan2(vz, vx)
    c = (x_m*x_m + z_m*z_m - l1*l1 - effective_length**2) / (2*l1*effective_length)
    if c < -1 - 1e-10 or c > 1 + 1e-10:
        return []
    elbow_magnitude = math.acos(max(-1.0, min(1.0, c)))  # law of cosines
    solutions = []
    for elbow in (elbow_magnitude, -elbow_magnitude):  # both elbow branches
        theta1 = math.atan2(z_m, x_m) - math.atan2(
            effective_length * math.sin(elbow), l1 + effective_length * math.cos(elbow)
        )
        relative_arm = elbow - gamma  # remove the combined-link offset to get the real arm angle
        for boom in _equivalent_readings(theta1, "boom", config):
            for arm in _equivalent_readings(relative_arm, "arm", config):
                angles = {"boom": boom, "arm": arm, "bucket": bucket_deg}
                fk = forward(angles, config)
                error = math.hypot(fk["x_m"] - x_m, fk["z_m"] - z_m)
                if error > 1e-8:  # every kept solution must hit the target in FK
                    continue
                if any(all(abs(angles[j] - old["joint_angles_deg"][j]) < 1e-6 for j in JOINTS) for old in solutions):
                    continue
                solutions.append({"joint_angles_deg": angles, "mathematical_residual_m": error})
    if seed is not None:
        solutions.sort(key=lambda s: sum((s["joint_angles_deg"][j] - seed[j])**2 for j in JOINTS))
    return solutions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    sub = parser.add_subparsers(dest="command", required=True)
    fk = sub.add_parser("fk", help="Calculate a pose from measured joint angles")
    for joint in JOINTS:
        fk.add_argument("--" + joint, type=float, required=True)
    ik = sub.add_parser("ik", help="Calculate endpoint angles; does not send them")
    ik.add_argument("--x-cm", type=float, required=True)
    ik.add_argument("--z-cm", type=float, required=True)
    ik.add_argument("--bucket", type=float, default=90.0)
    args = parser.parse_args()
    config = load_config(args.config)
    result = {
        "calibration_status": config["calibration_status"],
        "notice": "Calculation only. Offsets remain provisional; see the five-pose comparison and sensor scale notes. No motion is sent.",
        "origin": "boom base pivot; x forward, z upward; fixed swing plane"
    }
    try:
        if args.command == "fk":
            angles = {j: getattr(args, j) for j in JOINTS}
            result["joint_angles_deg"] = angles
            result.update(forward(angles, config))
            result["x_cm"] = result["x_m"] * 100
            result["z_cm"] = result["z_m"] * 100
        else:
            result["target_cm"] = {"x": args.x_cm, "z": args.z_cm}
            result["bucket_joint_deg"] = args.bucket
            result["solutions"] = inverse(args.x_cm / 100, args.z_cm / 100, args.bucket, config)
            if not result["solutions"]:
                result["notice"] += " No solution within the configured limits."
        print(json.dumps(result, indent=2))
    except (ValueError, KeyError) as exc:
        parser.exit(2, f"Error: {exc}\n")


if __name__ == "__main__":
    main()
