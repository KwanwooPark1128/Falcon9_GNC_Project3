"""Reproduce nominal geometry from the pinned webcast-derived CRS-11 dataset."""

import json
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "data" / "reference" / "crs11"


def extract_case() -> dict:
    def read(name):
        return json.loads((DATA / name).read_text(encoding="utf-8"))

    events = read("events.json")
    analysed = read("analysed.json")
    raw = read("stage1_raw.json")
    start, end = events["landing_start"], events["landing_end"]
    first = analysed["time"].index(float(start))
    last = analysed["time"].index(float(end))
    nearest = min(range(len(raw["time"])), key=lambda index: abs(raw["time"][index] - start))
    return {
        "source_start_epoch_s": start,
        "source_end_epoch_s": end,
        "event_interval_s": end - start,
        "raw_nearest_start": {key: raw[key][nearest] for key in ("time", "altitude", "velocity")},
        "initial_position_enu_m": [
            1000 * (analysed["downrange_distance"][first] - analysed["downrange_distance"][last]),
            0.0,
            1000 * analysed["altitude"][first],
        ],
        "initial_velocity_enu_mps": [
            analysed["velocity_x"][first],
            0.0,
            analysed["velocity_y"][first],
        ],
        "analysed_end_velocity_enu_mps": [
            analysed["velocity_x"][last],
            0.0,
            analysed["velocity_y"][last],
        ],
        "position_and_velocity_basis": (
            "Provider-computed channels; planar ground track mapped to model East"
        ),
        "time_basis": (
            "Source event annotations; "
            "neither precise engine telemetry nor a published fuel optimum"
        ),
        "target_basis": (
            "Zero terminal position and velocity are the project target, not the noisy end sample"
        ),
    }


if __name__ == "__main__":
    print(json.dumps(extract_case(), indent=2))
