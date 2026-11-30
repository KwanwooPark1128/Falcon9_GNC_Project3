"""Load the shared flight-informed comparison case and its source metadata."""

import hashlib
import json
from pathlib import Path

from .contracts import Estimate, LandingProblem
from .model import ModelParameters, physical_thrust_bounds

DEFAULT_CONFIG = Path(__file__).parent / "config" / "benchmark.json"


class BenchmarkNotReadyError(ValueError):
    """No reference trajectory is available for this case yet."""


def read_config(path: str | Path = DEFAULT_CONFIG) -> dict:
    """Read evidence/status without treating it as an executable benchmark."""
    return json.loads(Path(path).read_text(encoding="utf-8"))


def require_ready(config: dict) -> None:
    if config.get("status") != "defined":
        raise ValueError("The common problem definition is not available")


def data_digest(value) -> str:
    """Canonical JSON hash, stable across Windows/Linux line endings."""
    encoded = json.dumps(value, sort_keys=True, ensure_ascii=False, separators=(",", ":"))
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def load_config(path: str | Path = DEFAULT_CONFIG) -> dict:
    config = read_config(path)
    require_ready(config)
    return config


def planning_config(config, settings):
    """Keep the ground-contact target separate from the powered-phase handoff."""
    if config["time"].get("policy") != "optimized":
        return config
    from sim.contact import SOFT_SINK_MPS

    model = config["model"]
    gravity = model["gravity_mu_m3ps2"] / model["gravity_radius_m"] ** 2
    fraction = settings["coast_energy_fraction"]
    if not 0 < fraction < 1:
        raise ValueError("Coast energy fraction must be between zero and one")
    target = list(config["target"]["position_enu_m"])
    target[2] += fraction * SOFT_SINK_MPS**2 / (2 * gravity)
    return {**config, "target": {**config["target"], "position_enu_m": target}}


def make_problem(config: dict, initial_state: tuple[float, ...] | None = None) -> LandingProblem:
    """Use one conservative force envelope over the monotonic descent corridor."""
    require_ready(config)
    model = ModelParameters(**config["model"])
    initial = config["initial"]
    if initial_state is None:
        initial_state = tuple(
            initial["position_enu_m"] + initial["velocity_enu_mps"] + [initial["mass_kg"]]
        )
    maximum_altitude = config["comparison"]["altitude_corridor_m"][1]
    if initial_state[2] > maximum_altitude + 1e-9:
        raise ValueError("Initial height exceeds the declared experiment corridor")
    thrust_min, _ = physical_thrust_bounds(maximum_altitude, model)
    _, thrust_max = physical_thrust_bounds(0.0, model)
    if model.sea_level_thrust_min_n <= 0 or thrust_min >= thrust_max:
        raise ValueError("The powered landing case requires a sourced positive thrust floor")
    return LandingProblem(
        Estimate(0.0, initial_state[:3], initial_state[3:6], initial_state[6]),
        config["time"]["duration_s"],
        config["target"]["position_enu_m"],
        config["target"]["velocity_enu_mps"],
        (0.0, 0.0, -model.gravity_mu_m3ps2 / model.gravity_radius_m**2),
        thrust_min,
        thrust_max,
        tuple(config["source_ids"]),
        model=model,
        control_period_s=config["comparison"]["control_period_s"],
        pointing_rate_limit_deg_s=config["comparison"]["pointing_rate_limit_deg_s"],
        maximum_thrust_tilt_deg=config["comparison"]["maximum_thrust_tilt_deg"],
    )
