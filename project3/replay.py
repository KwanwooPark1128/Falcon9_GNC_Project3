"""Export a Project 3 episode to the existing Three.js flight viewer."""

from plant.dynamics import build_plant
from sim.replay import build_replay_doc, write_replay


def export_replay(cfg, result, score, path):
    document = build_replay_doc(result, build_plant(cfg), cfg)
    document["meta"]["scenario"] = "project3_terminal_landing"
    document["meta"]["scene"].update(kind="land", launch_position=None)
    document["meta"]["kpi"]["native_contact_success"] = bool(result.success)
    document["meta"]["kpi"]["success"] = bool(score["passed"])
    document["meta"]["project3"] = {
        "score": score,
        "time_policy": score.get("time_policy", "fixed"),
        "interpretation": (
            "Recorded simulation playback; targeting and physical contact are separate"
        ),
    }
    return write_replay(document, path)
