"""From the repository root: python -m project3 [audit|verify]."""

import argparse
import json

from .problem import BenchmarkNotReadyError
from .verification import audit, replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["audit", "verify"], nargs="?", default="audit")
    args = parser.parse_args()
    try:
        result = audit() if args.action == "audit" else replay()
    except (BenchmarkNotReadyError, ValueError) as error:
        print(json.dumps({"passed": False, "reason": str(error)}, indent=2))
        raise SystemExit(2) from None
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if args.action == "verify" and not result["passed"]:
        raise SystemExit(1)
    if args.action == "audit" and (
        not all(result["source_snapshot_matches"].values()) or not result["source_geometry_matches"]
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
