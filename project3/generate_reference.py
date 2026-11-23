"""Generate an independent feasible control fit at the literature duration.

The source supplies the time and physical model, not this control history.
This is not a fuel-optimality certificate or either closed-loop guidance law.
"""
import csv
import json
import platform
from pathlib import Path
from time import perf_counter

from .problem import data_digest, load_config
from .reference_dynamics import ignition_state
from .reference_profile import rk4_time_varying
from .profile_verification import verify_profile

OUTPUT=Path(__file__).resolve().parents[1]/'artifacts'/'project3'


def generate():
    import numpy as np
    import scipy
    from scipy.optimize import least_squares
    config=load_config();initial=ignition_state(config)
    # Numerical seed from our own earlier fit, not published SPARTAN controls.
    seed=[1.0291407975,1.2346069540,1.4386162834,1.5600985486,1.5088638730,1.5660384141]
    def profile_for(coefficients):
        return {'kind':'bernstein_thrust_angle','duration_s':config['terminal_time_s'],
            'angle_coefficients_rad':list(coefficients),'throttle_dip':0.0,
            'force_max_n':config['vehicle']['thrust_max_n'],
            'provenance':'Independent numerical control fit; not source control data or position interpolation'}
    # The paper allows a terminal vertical speed interval. Fit its descending
    # boundary, while retaining zero as the common nominal aim for error plots.
    fit_target=np.array([0.0,0.0,0.0,-0.5])
    def residual(coefficients):
        state=coarse_fit_rollout(config,initial,profile_for(coefficients))
        return (np.array([state[0],state[2],state[3],state[5]])-fit_target)/[1000,1000,100,100]
    start=perf_counter()
    result=least_squares(residual,seed,bounds=([0.0]*6,[3.141592653589793]*6),
        max_nfev=250,ftol=1e-9,xtol=1e-9,gtol=1e-8)
    elapsed=perf_counter()-start
    profile=profile_for([float(v) for v in result.x])
    step=config['numerics']['verification_integration_step_s']
    history,metrics=verify_profile(config,initial,profile,step)
    _,refined=verify_profile(config,initial,profile,step/2)
    g=config['environment']['gravity_mps2'];isp=config['vehicle']['specific_impulse_s'];f=profile['force_max_n'];p=config['prefix']
    paper_mass=p['initial_mass_kg']-(3*f*p['boostback_end_s']+f*config['terminal_time_s'])/(isp*g)
    summary={
        'scope':'Independent offline control fit; not SPARTAN reproduction, either completed guidance law, or Team 4 integrated GNC',
        'config_sha256':data_digest(config),
        'profile_sha256':data_digest(profile),
        'duration_source':'GS2021 Table 6: 303.5469 - 220.4583 = 83.0886 s',
        'initial_state_source':'Propagation of GS2021 boostback/coast equations to the reported ignition event',
        'ignition_state_enu_si':list(initial),
        'prefix_refinement_max_state_difference':max(abs(a-b) for a,b in zip(initial,ignition_state(config,.01))),
        'paper_fixed_thrust_final_mass_calculated_kg':paper_mass,
        'paper_fixed_thrust_final_mass_reported_kg':27905.5554,
        'solver':'scipy.optimize.least_squares; numerical boundary-value control fit, not fuel minimization',
        'solver_success':bool(result.success),'solver_message':str(result.message),
        'function_evaluations':int(result.nfev),'offline_generation_wall_s':elapsed,
        'versions':{'python':platform.python_version(),'numpy':np.__version__,'scipy':scipy.__version__},
        'fit_target_vertical_velocity_mps':float(fit_target[3]),
        'verification':metrics,'verification_half_step':refined,
        'acceptance':'Within declared research and numerical-solution tolerances; actual residuals are retained',
        'global_optimality_certified':False,
    }
    OUTPUT.mkdir(parents=True,exist_ok=True)
    (OUTPUT/'reference_profile.json').write_text(json.dumps(profile,sort_keys=True)+'\n',encoding='utf-8')
    (OUTPUT/'reference_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    with (OUTPUT/'reference_rollout.csv').open('w',newline='',encoding='utf-8') as stream:
        writer=csv.writer(stream)
        writer.writerow(['time_s','east_m','north_m','up_m','ve_mps','vn_mps','vu_mps','mass_kg','thrust_e_n','thrust_n_n','thrust_u_n'])
        for t,state,force in history:writer.writerow([t,*state,*force])
    print(json.dumps(summary,indent=2))
    if not result.success or not metrics['feasible'] or not refined['feasible']:
        raise SystemExit('Reference rejected; do not treat saved output as a successful landing')


def coarse_fit_rollout(config,initial,profile):
    from math import ceil
    count=ceil(config['terminal_time_s']/config['numerics']['reference_fit_step_s'])
    dt=config['terminal_time_s']/count;state=tuple(initial)
    for k in range(count):state=rk4_time_varying(state,k*dt,dt,profile,config)
    return state


if __name__=='__main__':generate()
