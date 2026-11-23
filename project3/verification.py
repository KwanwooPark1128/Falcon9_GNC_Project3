"""Standard-library-only replay of the saved continuous force profile."""
import json
from pathlib import Path
from .problem import data_digest, load_config
from .reference_dynamics import ignition_state
from .profile_verification import verify_profile

ARTIFACTS=Path(__file__).resolve().parents[1]/'artifacts'/'project3'


def replay(config,max_step=None):
    summary=json.loads((ARTIFACTS/'reference_summary.json').read_text(encoding='utf-8'))
    if data_digest(config)!=summary['config_sha256']:
        raise ValueError('Saved reference has a different configuration; regenerate it')
    profile_bytes=(ARTIFACTS/'reference_profile.json').read_bytes()
    if data_digest(json.loads(profile_bytes))!=summary['profile_sha256']:
        raise ValueError('Saved reference profile hash differs from the verified profile')
    profile=json.loads(profile_bytes)
    _,metrics=verify_profile(config,ignition_state(config),profile,
        max_step or config['numerics']['verification_integration_step_s'])
    return {'passed':metrics['feasible'],**metrics}


def audit():
    config=load_config()
    return {'benchmark_id':config['id'],'fixed_terminal_time_s':config['terminal_time_s'],
        'time_basis':config['sources']['terminal_time_s'],
        'ignition_state_enu_si':list(ignition_state(config)),
        'model_extension':config['comparison_extension']['note'],
        'terminal_velocity_condition':'Zero nominal aim; original vertical interval [-0.5,0.5] m/s. Actual numerical residuals are reported.',
        'guidance_algorithms':{'ZEMZEVGuidance':'not implemented','OptimizationGuidance':'not implemented'},
        'team4_native_integration':'Adapter contract prepared; full native plant/navigation run not verified in stage 1/2'}
