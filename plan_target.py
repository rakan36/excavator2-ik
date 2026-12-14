#!/usr/bin/env python3
"""Calculate an IK endpoint and export YAML for the existing ROS client. No motion."""
import argparse
import json
import math
from pathlib import Path
from excavator_ik import load_config, inverse


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--x-cm', type=float, required=True)
    p.add_argument('--z-cm', type=float, required=True)
    p.add_argument('--bucket', type=float, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--branch', type=int, default=None)
    a = p.parse_args()
    try:
        sols = inverse(a.x_cm/100, a.z_cm/100, a.bucket, load_config())
        if not sols:
            p.error('No solution within configured joint limits; no file written.')
        if a.branch is None and len(sols) != 1:
            print(json.dumps(sols, indent=2))
            p.error('Multiple solutions. Review them and select --branch with a zero-based index.')
        index = 0 if a.branch is None else a.branch
        if not 0 <= index < len(sols):
            p.error('Invalid branch index.')
        q = sols[index]['joint_angles_deg']
        lines = ['trajectory_name: excavator_ik_endpoint',
                 'description: Single local-plane IK endpoint; no collision-free path guarantee.',
                 'joints: [boom, arm, bucket]', 'waypoints:',
                 '  - name: ik_target', '    positions:']
        lines += [f'      {j}: {q[j]:.8f}' for j in ('boom','arm','bucket')]
        with a.output.open('x') as f:
            f.write('\n'.join(lines)+'\n')
        print(json.dumps({'target_cm':[a.x_cm,a.z_cm], 'joint_angles_deg':q,
                          'file':str(a.output.resolve()), 'motion_sent':False},indent=2))
    except (ValueError, OSError) as exc:
        p.exit(2, f'Error: {exc}\n')

if __name__ == '__main__':
    main()
