"""Turn scenarios.json entries into EpisodeSpec objects with reproducible sampling."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

from .episode import EpisodeSpec

SCENARIOS = Path(__file__).parent / "config" / "scenarios.json"
CASE_KEYS = {
    "id",
    "group",
    "sweep",
    "value",
    "navigation",
    "seeds",
    "basis",
    "note",
    "truth",
    "sensor",
    "filter",
    "initial",
    "mass_estimate_scale",
    "sample",
}


def load_cases(path=SCENARIOS):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    cases = {}
    for case in data["cases"]:
        unknown = set(case) - CASE_KEYS
        if unknown or not case.get("basis"):
            raise ValueError(f"{case.get('id')}: unknown keys {unknown} or missing basis")
        if case["id"] in cases:
            raise ValueError(f"Duplicate case id {case['id']}")
        cases[case["id"]] = case
    return cases


def _rng(seed, name):
    """One independent stream per (seed, variable): adding a variable changes no other."""
    import numpy as np

    digest = hashlib.sha256(f"p3:{seed}:{name}".encode()).digest()
    return np.random.default_rng(int.from_bytes(digest[:8], "big"))


def _draw(rule, seed, name):
    import numpy as np

    rng = _rng(seed, name)
    if rule["dist"] == "normal":
        sigma = np.asarray(rule["sigma"], float)
        clip = rule.get("clip_sigma", 3)
        values = np.asarray(rule.get("mean", 0.0)) + sigma * np.clip(
            rng.standard_normal(sigma.shape), -clip, clip
        )
        return values.tolist()
    if rule["dist"] == "uniform":
        return float(rng.uniform(rule["low"], rule["high"]))
    if rule["dist"] == "wind":  # horizontal NED velocity of the air
        speed = rng.uniform(0.0, rule["speed_max"])
        toward = rng.uniform(0.0, 2 * math.pi)
        return [float(speed * math.cos(toward)), float(speed * math.sin(toward)), 0.0]
    raise ValueError(f"Unknown distribution {rule['dist']}")


def expand(case, method, seed, *, time_policy="fixed"):
    """Paired by construction: only `method` differs between two methods."""
    sides = {side: dict(case.get(side, {})) for side in ("truth", "sensor", "filter")}
    values = dict(case.get("initial", {}))
    values["mass_estimate_scale"] = case.get("mass_estimate_scale", 1.0)
    for target, rule in case.get("sample", {}).items():
        drawn = _draw(rule, seed, target)
        if ":" in target:
            side, key = target.split(":", 1)
            sides[side][key] = drawn
        else:
            values[target] = drawn
    return EpisodeSpec(
        method=method,
        navigation=case["navigation"],
        seed=seed,
        case_id=case["id"],
        time_policy=time_policy,
        truth_overrides=sides["truth"],
        sensor_overrides=sides["sensor"],
        filter_overrides=sides["filter"],
        **values,
    )


def seeds(case):
    first, end = case["seeds"]
    return range(first, end)
