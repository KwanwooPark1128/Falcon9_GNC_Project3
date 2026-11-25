"""Common fixed-epoch targeting scores, separate from native contact classification."""

from math import isfinite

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
    return {
        **result,
        "checks": checks,
        "passed": all(checks.values()),
        "terminal_time_s": end_time,
        "terminal_time_error_s": end_time - target_time,
        "first_contact_time_s": contact_time,
        "guidance_updates": len(guidance_records),
        "guidance_compute_mean_s": sum(times) / len(times) if times else None,
        "guidance_compute_max_s": max(times) if times else None,
        "guidance_deadline_misses": deadline_misses,
        "native_contact": native_contact,
        "interpretation": (
            "Common fixed-time targeting score; native contact class is reported separately"
        ),
    }
