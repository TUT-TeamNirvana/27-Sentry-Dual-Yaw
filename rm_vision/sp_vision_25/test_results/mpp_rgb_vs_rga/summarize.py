from pathlib import Path
import csv,json,hashlib
import numpy as np
root=Path(__file__).resolve().parent

def describe(values):
 a=np.array(values,dtype=float)
 return {'mean_ms':float(a.mean()/1000),'p50_ms':float(np.percentile(a,50)/1000),'p95_ms':float(np.percentile(a,95)/1000),'max_ms':float(a.max()/1000)}

summary={}
for label in ['rga_A1','rgb_B','rga_A2']:
 path=root/label
 if not (path/'process.json').exists():continue
 proc=json.loads((path/'process.json').read_text());assert not proc['failed']
 assert json.loads((path/'exit.json').read_text())['exit_code']==0
 ports={};pooled=[]
 for c in range(1,5):
  rows=list(csv.DictReader((path/f'port{c}.csv').open()));assert len(rows)==1200
  assert [int(r['frame']) for r in rows]==list(range(1200))
  pooled+=rows
  ports[str(c)]={'frames':len(rows),'FPS_per_formal_duration':len(rows)/120,'total':describe([float(r['total_us']) for r in rows]),'mpp':describe([float(r['mpp_us']) for r in rows]),'color':describe([float(r['color_us']) for r in rows])}
 aff=json.loads((path/'thread_affinity.json').read_text());assert all(v==[4,5,6,7] for v in aff.values())
 samples=[json.loads(s) for s in (path/'monitor.jsonl').read_text().splitlines()]
 samples=[s for s in samples if 11<=s['elapsed_s']<=129]
 sensors={}
 for key in ['temperature_millic','frequency_khz']:
  sensors[key]={name:{'min':min(s[key][name] for s in samples if name in s[key]),'max':max(s[key][name] for s in samples if name in s[key])} for name in set().union(*(s[key].keys() for s in samples))}
 rss=[s['rss_kib'] for s in samples]
 summary[label]={'process':proc,'ports':ports,'pooled_total':describe([float(r['total_us']) for r in pooled]),'pooled_mpp':describe([float(r['mpp_us']) for r in pooled]),'pooled_color':describe([float(r['color_us']) for r in pooled]),'rss_mib':{'min':min(rss)/1024,'max':max(rss)/1024},'sensors':sensors,'thread_affinity_verified':True}
if len(summary)==3:
 a=[summary[k] for k in ['rga_A1','rga_A2']];b=summary['rgb_B']
 cpu=sum(x['process']['cpu_percent_one_core'] for x in a)/2
 arows=[r for k in ['rga_A1','rga_A2'] for c in range(1,5) for r in csv.DictReader((root/k/f'port{c}.csv').open())]
 total=describe([float(r['total_us']) for r in arows]);mpp=describe([float(r['mpp_us']) for r in arows]);color=describe([float(r['color_us']) for r in arows])
 summary['comparison']={'rga_CPU_percent_one_core':cpu,'rgb_CPU_percent_one_core':b['process']['cpu_percent_one_core'],'rgb_CPU_change_percent':(b['process']['cpu_percent_one_core']/cpu-1)*100,'rga_total':total,'rgb_total':b['pooled_total'],'rga_mpp':mpp,'rgb_mpp':b['pooled_mpp'],'rga_color':color,'rgb_color':b['pooled_color'],'rgb_mean_total_change_percent':(b['pooled_total']['mean_ms']/total['mean_ms']-1)*100,'rgb_p95_total_change_percent':(b['pooled_total']['p95_ms']/total['p95_ms']-1)*100}
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary['comparison'] if 'comparison' in summary else {k:v['process'] for k,v in summary.items()},indent=2))
