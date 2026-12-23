from pathlib import Path
import csv,json,statistics,collections
root=Path(__file__).resolve().parent

def stats(v):
 a=sorted(v)
 def q(p):
  k=(len(a)-1)*p;i=int(k);j=min(i+1,len(a)-1);return a[i]+(a[j]-a[i])*(k-i)
 return {'mean':statistics.mean(a),'p50':q(.5),'p95':q(.95),'max':max(a)}

result={}
for label in ['old_sdk_timeout100','new_sdk_timeout100']:
 p=root/label
 if not (p/'exit.json').exists():continue
 e=json.loads((p/'exit.json').read_text());v={'exit':e}
 if (p/'frames.csv').exists():
  allrows=list(csv.DictReader((p/'frames.csv').open()))
  rows=[r for r in allrows if 10<=float(r['received_s'])<130]
  assert rows and all(int(r['width'])==1280 and int(r['height'])==1024 for r in rows)
  stamps=[float(r['received_s']) for r in rows]
  v.update(total_frames=len(allrows),formal_frames=len(rows),formal_FPS=len(rows)/120,interval_FPS=(len(rows)-1)/(stamps[-1]-stamps[0]),host_dequeue_to_consumer_ms=stats([float(r['host_buffer_to_consumer_ms']) for r in rows]))
 calls=list(csv.DictReader((p/'sdk_calls.csv').open()))
 v['SDK_calls']={name:{'count':sum(r['call']==name for r in calls),'statuses':dict(collections.Counter(r['status'] for r in calls if r['call']==name)),'duration_ms':stats([float(r['duration_ms']) for r in calls if r['call']==name])} for name in ['get','process','release'] if any(r['call']==name for r in calls)}
 v['kernel_new_messages']=(p/'kernel_after.log').read_text().removeprefix((p/'kernel_before.log').read_text())
 maps=(p/'process_maps.txt').read_text();v['MVSDK_paths']=sorted(set(line.split()[-1] for line in maps.splitlines() if 'libMVSDK.so' in line))
 v['normal_cleanup']='CameraUnInit status=0' in (p/'run.log').read_text()
 result[label]=v
(root/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
