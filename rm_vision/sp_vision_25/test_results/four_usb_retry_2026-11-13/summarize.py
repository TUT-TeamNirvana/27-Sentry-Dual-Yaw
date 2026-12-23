from pathlib import Path
import json,csv,statistics,struct,hashlib
root=Path(__file__).resolve().parent;p=root/'mpp_run'
def stats(values):
 a=sorted(values)
 def q(x):
  k=(len(a)-1)*x;i=int(k);return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(k-i)
 return {'mean':statistics.mean(a),'p50':q(.5),'p95':q(.95),'max':max(a)}
s={'ports':{},'exit':json.loads((root/'case_exit.json').read_text()),'program':json.loads((p/'program_result.json').read_text())}
assert s['exit']['exit_code']==0 and s['program']['exit_code']==0
for i in range(1,5):
 allrows=list(csv.DictReader((p/f'port{i}.csv').open()));rows=[r for r in allrows if 10<=float(r['received_s'])<130];assert rows
 seq=[int(r['sequence']) for r in rows];assert all(b>a for a,b in zip(seq,seq[1:]))
 dims=struct.unpack('>II',(p/f'port{i}.png').read_bytes()[16:24]);assert dims==(1600,1300)
 s['ports'][f'5-1.{i}']={'total_BGR_frames':len(allrows),'formal_BGR_frames':len(rows),'BGR_FPS':len(rows)/120,'sequence_gap_count':sum(b-a-1 for a,b in zip(seq,seq[1:])),'host_complete_to_consumer_ms':stats([float(r['host_complete_to_consumer_ms']) for r in rows])}
before=json.loads((root/'bindings_before.json').read_text());after=json.loads((root/'bindings_after.json').read_text());s['driver_bindings_restored']=before==after;assert before==after and len(before)==8
samples=[json.loads(l) for l in (p/'monitor.jsonl').read_text().splitlines()];samples=[v for v in samples if 11<=v['elapsed_s']<=129]
s['sampled_process_CPU_percent_one_core']=statistics.mean(v['process_cpu_percent'] for v in samples);s['RSS_mib_range']=[min(v['rss_kib'] for v in samples)/1024,max(v['rss_kib'] for v in samples)/1024]
s['new_kernel_messages']=(p/'kernel_after.log').read_text().removeprefix((p/'kernel_before.log').read_text())
s['scope']='Live four-camera integrated USBCameraGroup, libuvc+MPP/RGA, same-process; no detector, navigation or serial; frame age excludes exposure and preceding USB transport. CPU sampled elapsed 11-129 seconds, 100%=one core.'
(root/'summary.json').write_text(json.dumps(s,indent=2)+'\n');print(json.dumps(s,indent=2))
