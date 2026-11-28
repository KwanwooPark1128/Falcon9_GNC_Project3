"""Require fixed-epoch targeting, actual ground contact and safe touchdown pose."""

from math import isfinite

from sim.contact import SOFT_HORIZONTAL_MPS, SOFT_RATE_RADPS, SOFT_SINK_MPS, SOFT_TILT_DEG

from .verification import profile_metrics


def evaluate_episode(config, rows, guidance_records, *, native_contact=None):
    result = profile_metrics(config, rows, reference=False)
    tolerance = config["evaluation"]["terminal_time_tolerance_s"]
    end_time = rows[-1][0]
    target_time = config["time"]["duration_s"]
    epoch_ok = abs(end_time - target_time) <= tolerance
    contact_time = None
    for previous, current in zip(rows[:-1], rows[1:], strict=True):
        if previous[3] > 0 >= current[3]:
            fraction = previous[3] / (previous[3] - current[3])
            contact_time = previous[0] + fraction * (current[0] - previous[0])
            break
    contact_epoch_ok = contact_time is None or abs(contact_time - target_time) <= tolerance
    statuses_ok = bool(guidance_records) and all(
        row["status"] in {"ok", "reference"} for row in guidance_records
    )
    times = [row["compute_time_s"] for row in guidance_records]
    deadline_misses = sum(
        not isfinite(t) or t < 0 or t > config["comparison"]["guidance_period_s"] for t in times
    )
    checks = {
        **result["checks"],
        "fixed_terminal_epoch": epoch_ok,
        "no_early_contact": contact_epoch_ok,
        "guidance_status": statuses_ok,
        "guidance_deadline": bool(times) and deadline_misses == 0,
    }
    targeting_passed = all(checks.values())
    contact = native_contact or {}

    def within(name, limit):
        value = contact.get(name)
        return value is not None and isfinite(value) and 0 <= value <= limit

    touchdown_checks = {
        "ground_contact": contact_time is not None,
        "touchdown_position": within(
            "position_error_m", config["evaluation"]["terminal_position_norm_m"]
        ),
        "touchdown_total_speed": within("speed_mps", config["evaluation"]["terminal_speed_mps"]),
        "touchdown_sink": within("sink_mps", SOFT_SINK_MPS),
        "touchdown_horizontal_speed": within("horizontal_speed_mps", SOFT_HORIZONTAL_MPS),
        "touchdown_upright": within("tilt_deg", SOFT_TILT_DEG),
        "touchdown_angular_rate": within("rate_radps", SOFT_RATE_RADPS),
        "native_soft_contact": contact.get("classification") == "soft",
    }
    checks.update(touchdown_checks)
    return {
        **result,
        "checks": checks,
        "passed": all(checks.values()),
        "targeting_passed": targeting_passed,
        "contact_quality_passed": all(touchdown_checks.values()),
        "terminal_time_s": end_time,
        "terminal_time_error_s": end_time - target_time,
        "first_contact_time_s": contact_time,
        "guidance_updates": len(guidance_records),
        "guidance_compute_mean_s": sum(times) / len(times) if times else None,
        "guidance_compute_max_s": max(times) if times else None,
        "guidance_deadline_misses": deadline_misses,
        "native_contact": native_contact,
        "interpretation": (
            "Success requires fixed-time targeting, actual soft contact, upright pose and deadlines"
        ),
    }
