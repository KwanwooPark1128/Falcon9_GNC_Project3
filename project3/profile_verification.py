"""Fine-step independent continuous-dynamics checks; standard library only."""

from math import ceil, sqrt

from .reference_profile import rk4_time_varying, thrust_at


def verify_profile(config, initial, profile, max_step):
    duration=config["terminal_time_s"]
    if abs(profile["duration_s"]-duration)>1e-9:
        raise ValueError("Profile changes the common terminal epoch")
    count=ceil(duration/max_step);dt=duration/count
    state=tuple(initial)
    history=[(0.0,state,thrust_at(0.0,profile))]
    for k in range(count):
        state=rk4_time_varying(state,k*dt,dt,profile,config)
        time=(k+1)*dt
        history.append((time,state,thrust_at(time,profile)))
    forces=[sqrt(sum(v*v for v in row[2])) for row in history]
    target=config["target"];tol=config["verification_tolerances"]
    lower_vz,upper_vz=target["paper_vertical_velocity_interval_mps"]
    metrics={
        "terminal_position_norm_m":sqrt(sum((state[i]-target["position_enu_m"][i])**2 for i in range(3))),
        "terminal_velocity_norm_mps":sqrt(sum((state[i+3]-target["velocity_enu_mps"][i])**2 for i in range(3))),
        "terminal_vertical_velocity_mps":state[5],
        "terminal_vertical_constraint_violation_mps":max(0,lower_vz-state[5],state[5]-upper_vz),
        "inside_literal_source_vertical_interval":bool(lower_vz<=state[5]<=upper_vz),
        "final_mass_kg":state[6],"propellant_kg":initial[6]-state[6],
        "minimum_altitude_m":min(row[1][2] for row in history),
        "first_ground_crossing_s":next((row[0] for row in history if row[1][2]<0),None),
        "minimum_mass_kg":min(row[1][6] for row in history),
        "maximum_thrust_n":max(forces),"minimum_thrust_n":min(forces),
        "terminal_epoch_s":history[-1][0],"max_integration_step_s":dt,
    }
    metrics["feasible"]=bool(metrics["terminal_position_norm_m"]<=tol["terminal_position_norm_m"]
        and metrics["terminal_velocity_norm_mps"]<=tol["terminal_velocity_norm_mps"]
        and metrics["terminal_vertical_constraint_violation_mps"]<=tol["terminal_vertical_solution_tolerance_mps"]
        and metrics["minimum_altitude_m"]>=-tol["ground_numerical_tolerance_m"]
        and metrics["minimum_mass_kg"]>=config["vehicle"]["dry_mass_kg"]
        and metrics["maximum_thrust_n"]<=config["vehicle"]["thrust_max_n"]+tol["thrust_numerical_tolerance_n"]
        and metrics["minimum_thrust_n"]>=config["comparison_extension"]["thrust_min_n"]-tol["thrust_numerical_tolerance_n"])
    return history,metrics
