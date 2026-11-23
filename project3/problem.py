"""Common configuration approval gate; the replacement case is still pending."""

import json
import hashlib
from pathlib import Path

from .contracts import Estimate, LandingProblem

DEFAULT_CONFIG = Path(__file__).parent / "config" / "benchmark.json"


class BenchmarkNotReadyError(ValueError):
    """The common case has not passed the literature/provenance review."""


def read_config(path: str | Path = DEFAULT_CONFIG) -> dict:
    """Read evidence/status without treating it as an executable benchmark."""
    return json.loads(Path(path).read_text(encoding="utf-8"))


def require_ready(config: dict) -> None:
    if config.get("status") != "approved":
        raise BenchmarkNotReadyError(
            "No approved final-landing-burn benchmark. The 56 km / 83.0886 s "
            "case and zero-minimum-thrust extension were withdrawn. "
            "See docs/project3/LITERATURE_REVIEW.md."
        )


def data_digest(value) -> str:
    """Canonical JSON hash, stable across Windows/Linux line endings."""
    return hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=False,separators=(",",":")).encode("utf-8")).hexdigest()


def load_config(path: str | Path = DEFAULT_CONFIG) -> dict:
    config = read_config(path)
    require_ready(config)
    return config


def make_problem(config: dict, ignition_state: tuple[float, ...]) -> LandingProblem:
    """Build a case only after its state, time and net-force limits are approved.

    Pressure-dependent thrust limits require an explicit adapter before this
    constant-envelope contract can represent the replacement research model.
    """
    require_ready(config)
    limits = config["net_thrust_limits_n"]
    if limits["min"] <= 0:
        raise ValueError("The powered landing case requires a sourced positive thrust floor")
    return LandingProblem(
        Estimate(0.0, ignition_state[:3], ignition_state[3:6], ignition_state[6]),
        config["terminal_time_s"],
        config["target"]["position_enu_m"],
        config["target"]["velocity_enu_mps"],
        (0.0, 0.0, -config["environment"]["gravity_mps2"]),
        limits["min"],
        limits["max"],
        tuple(config["source_ids"]),
        config["target"].get("vertical_velocity_interval_mps"),
    )
