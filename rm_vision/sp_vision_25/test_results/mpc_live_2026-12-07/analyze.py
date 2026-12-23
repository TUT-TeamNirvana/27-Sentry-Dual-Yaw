"""Compare host-sampled command and feedback; no full sensor/control latency claim."""
import argparse,json,math
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('records',nargs='+');p.add_argument('--skip',type=float,default=5);a=p.parse_args()
results={}
for name in a.records:
 rows=[json.loads(s) for s in Path(name).read_text().splitlines()]
 active=[r for r in rows if r['t']>=a.skip and r['control']==1]
 if not active:raise SystemExit('No active post-warmup samples: '+name)
 t=np.array([r['t'] for r in active]);out={'records':len(rows),'formal_records':len(active),'formal_s':float(t[-1]-t[0]),'control_fraction':sum(r['control'] for r in rows)/len(rows),'feedback_modes':sorted(set(r['feedback_mode'] for r in rows)),'command_fire_max':max(r['command_fire'] for r in rows),'dt_median_ms':float(np.median(np.diff(t))*1000),'dt_p95_ms':float(np.percentile(np.diff(t),95)*1000)}
 for axis,limit in [('yaw',40),('pitch',80)]:
  plan=np.unwrap([r['plan_'+axis] for r in active]);actual=np.unwrap([r['gimbal_'+axis] for r in active]);target=np.unwrap([r['target_'+axis] for r in active]);vel=np.array([r['gimbal_'+axis+'_vel'] for r in active]);pv=np.array([r['plan_'+axis+'_vel'] for r in active]);acc=np.array([r['plan_'+axis+'_acc'] for r in active]);e=(actual-plan)*180/math.pi;et=(actual-target)*180/math.pi
  candidates=[]
  keep=(t>t[0]+.3)&(t<t[-1]-.3)
  for lag in np.arange(-.25,.251,.002):
   shifted=np.interp(t[keep]-lag,t,plan)
   candidates.append((float(np.sqrt(np.mean((actual[keep]-shifted)**2))),float(lag*1000)))
  best=min(candidates)
  out[axis]={'plan_tracking_rmse_deg':float(np.sqrt(np.mean(e**2))),'plan_tracking_p95_abs_deg':float(np.percentile(abs(e),95)),'plan_tracking_max_abs_deg':float(max(abs(e))),'plan_tracking_bias_deg':float(np.mean(e)),'target_tracking_rmse_deg':float(np.sqrt(np.mean(et**2))),'planner_distortion_rmse_deg':float(np.sqrt(np.mean(((plan-target)*180/math.pi)**2))),'feedback_velocity_rmse_vs_plan_rad_s':float(np.sqrt(np.mean((vel-pv)**2))),'acc_limit_reference_rad_s2':limit,'acc_abs_p95_rad_s2':float(np.percentile(abs(acc),95)),'acc_abs_max_rad_s2':float(max(abs(acc))),'near_acc_limit_fraction':float(np.mean(abs(acc)>=.98*limit)),'alignment_lag_best_ms':best[1],'aligned_rmse_deg':best[0]*180/math.pi,'alignment_note':'host-sampled signal alignment; positive means feedback follows an earlier plan; not transport or full-system latency','feedback_range_deg':[float(min(actual)*180/math.pi),float(max(actual)*180/math.pi)]}
 results[Path(name).stem]=out
print(json.dumps(results,indent=2))
