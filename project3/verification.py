"""Standard-library-only replay of the saved continuous force profile."""
import json
from pathlib import Path
from .problem import data_digest, read_config, require_ready
from .reference_dynamics import ignition_state
from .profile_verification import verify_profile

ARTIFACTS=Path(__file__).resolve().parents[1]/'artifacts'/'project3'


def replay(config,max_step=None):
    require_ready(config)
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
    config=read_config()
    return {'benchmark_id':config['id'],'status':config['status'],
        'ready_for_guidance_comparison':False,
        'fixed_terminal_time_s':None,
        'ignition_state_enu_si':None,
        'withdrawn_case':config['withdrawn_case'],
        'missing_evidence':config['missing_evidence'],
        'literature_review':'docs/project3/LITERATURE_REVIEW.md',
        'guidance_algorithms':{'ZEMZEVGuidance':'not implemented','OptimizationGuidance':'not implemented'},
        'team4_native_integration':'Adapter contract prepared; full native plant/navigation run not verified in stage 1/2'}
