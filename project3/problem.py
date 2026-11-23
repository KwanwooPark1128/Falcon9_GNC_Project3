"""Single configuration loader and traceable literature-prefix propagation."""

import json
import hashlib
from pathlib import Path

from .contracts import Estimate, LandingProblem

DEFAULT_CONFIG = Path(__file__).parent / "config" / "benchmark.json"


def data_digest(value) -> str:
    """Canonical JSON hash, stable across Windows/Linux line endings."""
    return hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=False,separators=(",",":")).encode("utf-8")).hexdigest()


def load_config(path: str | Path = DEFAULT_CONFIG) -> dict:
    config = json.loads(Path(path).read_text(encoding="utf-8"))
    duration = config["prefix"]["paper_touchdown_s"] - config["prefix"]["landing_ignition_s"]
    if abs(duration - config["terminal_time_s"]) > 1e-8:
        raise ValueError("Landing duration differs from the cited event-time subtraction")
    return config


def make_problem(config: dict, ignition_state: tuple[float, ...]) -> LandingProblem:
    return LandingProblem(
        Estimate(0.0, ignition_state[:3], ignition_state[3:6], ignition_state[6]),
        config["terminal_time_s"],
        config["target"]["position_enu_m"],
        config["target"]["velocity_enu_mps"],
        (0.0, 0.0, -config["environment"]["gravity_mps2"]),
        config["comparison_extension"]["thrust_min_n"],
        config["vehicle"]["thrust_max_n"],
        ("GS2021", "PROJECT3_VARIABLE_THRUST_EXTENSION"),
        tuple(config["target"]["paper_vertical_velocity_interval_mps"]),
    )
