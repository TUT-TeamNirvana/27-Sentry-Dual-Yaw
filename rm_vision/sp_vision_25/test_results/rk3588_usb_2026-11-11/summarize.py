"""Aggregate preserved frame records. MB is decimal; timestamps are host monotonic."""
import csv
import json
from pathlib import Path
import numpy as np

root=Path(__file__).resolve().parent


def rows(path):
    if not path.exists():
        return []
    with path.open() as f:
        return list(csv.DictReader(f))


def distribution(values):
    a=np.array(list(values),dtype=float)
    return None if not len(a) else {'count':len(a),'mean':float(a.mean()),'p50':float(np.percentile(a,50)),
                                   'p95':float(np.percentile(a,95)),'max':float(a.max())}


reports=[]
for run in sorted((root/'runs').iterdir()):
    if not run.is_dir():
        continue
    meta=json.loads((run/'command.json').read_text()) if (run/'command.json').exists() else {}
    command=meta.get('command',[])
    binary=next((i for i,x in enumerate(command) if Path(x).name in ['camera_bench','pipeline_bench']),None)
    seconds=float(command[binary+2]) if binary is not None else 5
    ncam=len(command)-(binary+7) if binary is not None else 1
    parameters={'backend':command[binary+1],'duration_s':seconds,'fps':float(command[binary+3]),
                'width':int(command[binary+4]),'height':int(command[binary+5]),'devices':command[binary+7:]} if binary is not None else {}
    capture={}
    for i in range(ncam):
        name=f'cam{i}'
        path=run/(name+'_capture.csv')
        if not path.exists():path=run/(name+'.csv')
        capture[name]=rows(path)
    all_frames=[x for values in capture.values() for x in values]
    if not all_frames:
        reports.append({'run':run.name,'parameters':parameters,'data_valid':False,
                        'exit':json.loads((run/'exit.json').read_text()) if (run/'exit.json').exists() else None})
        continue
    timing={}
    if (run/'timing.txt').exists():
        timing={k:int(v) for k,v in (x.split('=') for x in (run/'timing.txt').read_text().splitlines())}
    start=timing.get('start_monotonic_ns',min(int(x['host_dequeue_ns']) for x in all_frames))
    warmup=10 if seconds>10 else 0
    begin=start+int(warmup*1e9); end=start+int(seconds*1e9)
    duration=(end-begin)/1e9
    valid={k:[x for x in v if begin<=int(x['host_dequeue_ns'])<end] for k,v in capture.items()}
    camera_report={}
    consumers=rows(run/'consumer.csv')
    for name,frames in valid.items():
        dec=[x for x in rows(run/(name+'_decode.csv')) if begin<=int(x['end_ns'])<end]
        consumer=[x for x in consumers if x['camera']==name and begin<=int(x['consume_ns'])<end and x['stale']=='0']
        sizes=[int(x['bytesused']) for x in frames]
        sequences=np.array([int(x['sequence']) for x in frames],dtype=np.int64)
        gaps=np.diff(sequences)
        camera_report[name]={'frames':len(frames),'capture_fps':len(frames)/duration,
            'jpeg_bytes':sum(sizes),'MB_s':sum(sizes)/duration/1e6,'Mbit_s':sum(sizes)*8/duration/1e6,
            'frame_bytes_mean':float(np.mean(sizes)) if sizes else None,'frame_bytes_max':max(sizes,default=0),
            'sequence_gap_events':int((gaps>1).sum()),'sequence_missing_indices':int(np.maximum(gaps-1,0).sum()),
            'decode_fps':sum(int(x['success']) for x in dec)/duration,'consumer_fps':len(consumer)/duration,
            'decode_us':distribution(int(x['total_us']) for x in dec),
            'mpp_us':distribution(int(x['mpp_us']) for x in dec) if parameters.get('backend')=='mpp' else None,
            'rga_us':distribution(int(x['rga_us']) for x in dec) if parameters.get('backend')=='mpp' else None,
            'consumer_age_us':distribution(int(x['age_us']) for x in consumer),
            'v4l2_flags':sorted(set(x.get('v4l2_flags','unrecorded') for x in frames)),
            'timestamp_sources':sorted(set(x['timestamp_source'] for x in frames))}
    total=sum(x['MB_s'] for x in camera_report.values())
    for item in camera_report.values():item['byte_share']=item['MB_s']/total if total else None
    for window in [1,10]:
        output=[]
        for j in range(int(duration//window)):
            lo=begin+int(j*window*1e9);hi=lo+int(window*1e9)
            entries={name:[x for x in frames if lo<=int(x['host_dequeue_ns'])<hi] for name,frames in valid.items()}
            total_bytes=sum(sum(int(x['bytesused']) for x in frames) for frames in entries.values())
            for name,frames in entries.items():
                sizes=[int(x['bytesused']) for x in frames];size=sum(sizes)
                output.append({'camera':name,'window_start_s':warmup+j*window,'window_seconds':window,'frames':len(frames),
                  'jpeg_bytes':size,'frame_bytes_mean':float(np.mean(sizes)) if sizes else 0,'frame_bytes_max':max(sizes,default=0),
                  'MB_s':size/window/1e6,'Mbit_s':size*8/window/1e6,'total_MB_s':total_bytes/window/1e6,
                  'byte_share':size/total_bytes if total_bytes else 0,'target_B_over_4_MB_s':'unavailable_no_four_way_baseline',
                  'budget_deviation':'not_evaluable','over_budget':'not_evaluable'})
        if output:
            with (run/f'windows_{window}s.csv').open('w') as f:
                writer=csv.DictWriter(f,fieldnames=output[0].keys());writer.writeheader();writer.writerows(output)
    monitor=[x for x in (json.loads(line) for line in (run/'monitor.jsonl').read_text().splitlines())
             if begin/1e9<=x['monotonic_s']<end/1e9 and x.get('tracked_comm') in ['camera_bench','pipeline_bench']] if (run/'monitor.jsonl').exists() else []
    resource={'process_cpu_percent':distribution(x['process_cpu_percent'] for x in monitor),
              'rss_kib':distribution(x['rss_kib'] for x in monitor),
              'temperature_max_millic':max((v for x in monitor for v in x['temperature_millic'].values()),default=None)}
    report={'run':run.name,'parameters':parameters,'warmup_s_excluded':warmup,'formal_duration_s':duration,
            'all_requested_cameras_received':all(x['frames']>0 for x in camera_report.values()),
            'cameras':camera_report,'total_MB_s':total,'resources':resource,'timing':timing,
            'counters':rows(run/'counters.csv'),
            'exit':json.loads((run/'exit.json').read_text()) if (run/'exit.json').exists() else None}
    (run/'summary.json').write_text(json.dumps(report,indent=2))
    reports.append(report)
(root/'all_summaries.json').write_text(json.dumps(reports,indent=2))
print(json.dumps([{'run':x['run'],'all_received':x.get('all_requested_cameras_received'),
                  'MB_s':round(x.get('total_MB_s',0),3),'fps':[round(y['capture_fps'],2) for y in x.get('cameras',{}).values()]} for x in reports]))
