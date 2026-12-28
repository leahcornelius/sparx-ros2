"""Compare legacy and staged guard calibration without loading the serial driver."""

import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path

import yaml

from pi_guard.service import migrate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("legacy", type=Path, help="copy of the effective Pi 3 base.yaml")
    parser.add_argument("--staged", type=Path, help="optional guard base.yaml copy")
    parser.add_argument(
        "--approved-throttle-delta", action="store_true",
        help="accept the owner-verified true-to-false throttle inversion change",
    )
    parser.add_argument(
        "--approved-steering-delta", action="store_true",
        help="require the owner-verified steering inversion flip of 28 December 2026",
    )
    args = parser.parse_args()
    try:
        calibration = migrate(args.legacy)
        if args.staged is not None:
            expected = (replace(calibration, invert_throttle=False)
                        if args.approved_throttle_delta and calibration.invert_throttle
                        else calibration)
            if args.approved_steering_delta:
                expected = replace(expected, invert_steering=not calibration.invert_steering)
            if migrate(args.staged) != expected:
                parser.error("staged calibration differs from the legacy baseline")
            tree = yaml.safe_load(args.staged.read_text())
            node = tree.get("/sparx_base_node", tree.get("sparx_base_node"))
            if node["ros__parameters"].get("arm_on_start") is not False:
                parser.error("staged arm_on_start must be explicitly false")
    except (KeyError, TypeError, ValueError, OSError, yaml.YAMLError) as error:
        parser.error(f"configuration rejected ({error})")
    print(json.dumps({"legacy": asdict(calibration),
                      "approved_throttle_delta": args.approved_throttle_delta,
                      "approved_steering_delta": args.approved_steering_delta,
                      "staged": asdict(expected) if args.staged is not None else None},
                     indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
