"""Restart the calibrated observer two seconds into cooldown, holding the plant and sensor log fixed."""
import json
import random
import sys
from pathlib import Path
sys.path.insert(0, '/home/bam/robot_thermal_performance/tools')
import winding_bound_calibrated as w

def evaluate(seed):
    m=w.m2
    plant,ambient=m.draw_plant(seed)
    e1=m.e1_record(plant,ambient,random.Random(seed),check_pause_s=w.CHECK_PAUSE_S)
    fit=w.fit(w.PRIOR,e1["times"],e1["currents"],e1["board"],winding=e1["winding"],free=m.FREE)
    members=w.posterior_members(fit,w.member_z())
    duty,duration=m.held_out_profiles()["heat_cool_12a"]
    times,currents,truth=m.plant_run(plant,random.Random(w.SERVICE_AMBIENT_SEED_BASE+seed).uniform(*m.AMBIENT_RANGE_C),duty,duration)
    rec=m.log(times,currents,truth,random.Random(seed+80000))
    cut=rec["times"].index(1262)
    assert rec['currents'][cut]==0
    observed={k:rec[k] for k in ('times','currents','board')}
    def bound(record):
        return [max(sample) for sample in zip(*(w.wbe._filter_track(member,record) for member in members),strict=True)]
    continuous=bound(observed)[cut:]
    restarted=bound({k:v[cut:] for k,v in observed.items()})
    actual=[x[w.th.W] for x in rec['truth'][cut+1:]]
    assert len(actual)==len(continuous)==len(restarted)
    return dict(seed=seed,samples=len(actual),first_true_c=actual[0],first_board_c=rec['board'][cut+1],first_continuous_c=continuous[0],first_restart_c=restarted[0],
                continuous=w.wbe._score(continuous,actual),restart=w.wbe._score(restarted,actual))
for seed in (300,301,302,303):
    result=evaluate(seed)
    (Path(__file__).parent/f'{seed}.json').write_text(json.dumps(result,indent=2)+'\n')
    print(seed,result['continuous']['holds_share'],result['restart']['holds_share'],result['restart']['worst_shortfall_c'],flush=True)
