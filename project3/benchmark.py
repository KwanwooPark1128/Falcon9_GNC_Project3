"""Repeat the native pipeline and retain timing and targeting evidence."""

import argparse
import importlib.metadata
import json
import os
import platform
from pathlib import Path

from .native import run_native


def benchmark(repeats=3, navigation="identity"):
    if repeats < 1:
        raise ValueError("At least one repetition is required")
    runs = [run_native("optimization", navigation)[1] for _ in range(repeats)]
    return {
        "passed": all(run["passed"] for run in runs),
        "navigation": navigation,
        "repetitions": repeats,
        "platform": platform.platform(),
        "processor": platform.processor(),
        "logical_cpus": os.cpu_count(),
        "python": platform.python_version(),
        "versions": {
            name: importlib.metadata.version(name)
            for name in ["numpy", "scipy", "casadi", "clarabel", "threadpoolctl"]
        },
        "timing_scope": "Full guidance adapter call; preflight preparation is reported separately",
        "guidance_calls": sum(run["guidance_updates"] for run in runs),
        "deadline_misses": sum(run["guidance_deadline_misses"] for run in runs),
        "worst_guidance_time_s": max(run["guidance_compute_max_s"] for run in runs),
        "runs": runs,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--navigation", choices=["identity", "synthetic_eskf"], default="identity")
    parser.add_argument("--output", type=Path, default=Path("results/realtime_benchmark.json"))
    args = parser.parse_args()
    report = benchmark(args.repeats, args.navigation)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "runs"}, indent=2))
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
