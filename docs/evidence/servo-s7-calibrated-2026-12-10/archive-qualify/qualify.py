"""Exercise the existing S7 duty after E1 on its simulated motor, keeping scorer truth out of the fit."""
import json, random, math, sys
from pathlib import Path
sys.path.insert(0,'/home/bam/robot_thermal_performance/tools')
import winding_bound_calibrated as w
import servo_m4_can16 as s
m=w.m2
e1=m.e1_record(s.TRUTH,s.TRUE_AMBIENT_C,random.Random(400),check_pause_s=w.CHECK_PAUSE_S)
fit=w.fit(w.PRIOR,e1['times'],e1['currents'],e1['board'],winding=e1['winding'],free=m.FREE)
members=w.posterior_members(fit,w.member_z())
rows=[]
for case,fault,condition in [('nominal',None,None),('warm_room',None,'warm_room'),('low_cap','cap_below_peak',None),('low_current','current_sense_low',None),('dead_sensor','stuck_thermistor',None)]:
    readings,truth,_=s.simulate('S7',fault=fault,condition=condition)
    rec=dict(times=readings.t_s,board=readings.board_c,currents=(readings.current_a[0],)+readings.current_a[:-1])
    upper=[max(c) for c in zip(*(w.wbe._filter_track(member,rec) for member in members),strict=True)]
    truth_w=truth.winding_c[1:]
    assert len(upper)==len(truth_w)==1799
    stock=s.check('S7',readings)
    _,pred_board=s.observe(readings,fit.params)
    delta=max(abs(a-b) for a,b in zip(pred_board,readings.board_c,strict=True))
    cap=s.WINDING_CAP_C if case!='low_cap' else math.floor(max(upper))-5
    rows.append(dict(case=case,peak_upper_c=max(upper),peak_hidden_c=max(truth_w),cap_c=cap,cap_ok=max(upper)<cap,
                     thermistor_max_error_c=delta,thermistor_ok=delta<=s.THERMISTOR_TOL_C,
                     stock_failures=[m['name'] for m in stock['measurements'] if m['outcome']=='fail'],
                     upper_coverage=w.wbe._score(upper,truth_w),initial_current_a=readings.current_a[0]))
    print(case,rows[-1],flush=True)
(Path(__file__).parent/'results.json').write_text(json.dumps(rows,indent=2)+'\n')
