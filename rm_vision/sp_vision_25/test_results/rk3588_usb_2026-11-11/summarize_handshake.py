import csv
import hashlib
import json
from pathlib import Path
from statistics import mean

root=Path(__file__).resolve().parent/'handshake'


def read_csv(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def distribution(values):
    values=sorted(values)
    if not values:return None
    def percentile(p):
        x=(len(values)-1)*p;i=int(x);f=x-i
        return values[i]*(1-f)+values[min(i+1,len(values)-1)]*f
    return {'count':len(values),'mean':mean(values),'p50':percentile(.5),'p95':percentile(.95),'max':values[-1],'min':values[0]}


reports=[]
for directory in sorted(root.glob('*payload*')):
    if not directory.is_dir() or not (directory/'counters.csv').exists():continue
    meta=json.loads((directory/'command.json').read_text())
    cmd=meta['command'];i=next(i for i,v in enumerate(cmd) if Path(v).name=='uvc_bandwidth')
    duration=float(cmd[i+2]);warmup=10 if duration>=130 else 0
    start=int((directory/'timing.txt').read_text().split('=')[1].strip());begin=start+int(warmup*1e9);end=start+int(duration*1e9)
    seconds=duration-warmup;ports=cmd[i+7:]
    captures={port:[x for x in read_csv(directory/f'port{port}_frames.csv') if begin<=int(x['host_callback_ns'])<end] for port in ports}
    summaries={}
    for port,frames in captures.items():
        sizes=[int(x['jpeg_frame_bytes']) for x in frames];valid=[x for x in frames if x['valid']=='1']
        gaps=[int(b['sequence'])-int(a['sequence']) for a,b in zip(frames,frames[1:])]
        summaries[port]={'received_frames':len(frames),'complete_and_decoded_frames':len(valid),'fps':len(frames)/seconds,
            'jpeg_bytes':sum(sizes),'MB_s':sum(sizes)/seconds/1e6,'Mbit_s':sum(sizes)*8/seconds/1e6,
            'frame_bytes_mean':mean(sizes) if sizes else 0,'frame_bytes_max':max(sizes,default=0),
            'sequence_gap_events':sum(x>1 for x in gaps),'missing_callback_sequence_indices':sum(max(0,x-1) for x in gaps),
            'jpeg_validation_us':distribution([int(x['validation_us']) for x in frames]),
            'decoded_dimensions':sorted(set((int(x['decoded_width']),int(x['decoded_height'])) for x in frames)),
            'invalid_frames':len(frames)-len(valid)}
    total=sum(x['MB_s'] for x in summaries.values())
    for item in summaries.values():item['byte_share']=item['MB_s']/total if total else 0
    for window in [1,10]:
        data=[]
        for n in range(int(seconds//window)):
            lo=begin+int(n*window*1e9);hi=lo+int(window*1e9)
            groups={p:[x for x in fs if lo<=int(x['host_callback_ns'])<hi] for p,fs in captures.items()}
            total_bytes=sum(sum(int(x['jpeg_frame_bytes']) for x in frames) for frames in groups.values())
            for port,frames in groups.items():
                sizes=[int(x['jpeg_frame_bytes']) for x in frames];amount=sum(sizes)
                data.append({'port':port,'start_s':warmup+n*window,'seconds':window,'frames':len(frames),'jpeg_bytes':amount,
                    'mean_frame_bytes':mean(sizes) if sizes else 0,'max_frame_bytes':max(sizes,default=0),
                    'MB_s':amount/window/1e6,'Mbit_s':amount*8/window/1e6,'total_MB_s':total_bytes/window/1e6,
                    'byte_share':amount/total_bytes if total_bytes else 0})
        if data:
            with (directory/f'windows_{window}s.csv').open('w') as f:
                writer=csv.DictWriter(f,fieldnames=data[0].keys());writer.writeheader();writer.writerows(data)
    monitor=[]
    for line in (directory/'monitor.jsonl').read_text().splitlines():
        item=json.loads(line)
        if begin/1e9<=item['monotonic_s']<end/1e9 and item.get('tracked_comm')=='uvc_bandwidth':monitor.append(item)
    config={'capture_path':'experimental libuvc/libusb, not repository V4L2','requested_payload_bytes':int(cmd[i+1]),
        'fps':int(cmd[i+3]),'width':int(cmd[i+4]),'height':int(cmd[i+5]),'ports':ports,
        'validation':'software JPEG decoding of every delivered callback frame',
        'timestamp_source':'host_callback CLOCK_MONOTONIC; excludes exposure and USB waiting',
        'compression_controls':'unchanged','exposure':'unchanged','budget_enforcement':'endpoint alternate selection only; no B/4 JPEG byte-rate control'}
    (directory/'effective_config.json').write_text(json.dumps(config,indent=2))
    report={'run':directory.name,'configuration':config,'config_sha256':hashlib.sha256((directory/'effective_config.json').read_bytes()).hexdigest(),
        'warmup_s_excluded':warmup,'formal_duration_s':seconds,'ports':summaries,'total_MB_s':total,'total_Mbit_s':total*8,
        'frame_rate_fairness_Jain':sum(x['fps'] for x in summaries.values())**2/(len(summaries)*sum(x['fps']**2 for x in summaries.values())) if total else None,
        'byte_rate_fairness_Jain':total**2/(len(summaries)*sum(x['MB_s']**2 for x in summaries.values())) if total else None,
        'resource_samples':len(monitor),'process_cpu_percent':distribution([x['process_cpu_percent'] for x in monitor]),
        'rss_kib':distribution([x['rss_kib'] for x in monitor]),
        'per_core_load_percent':{cpu:distribution([x['cpu_load_percent'][cpu] for x in monitor]) for cpu in (monitor[0]['cpu_load_percent'] if monitor else [])},
        'temperature_max_millic':max((t for x in monitor for t in x['temperature_millic'].values()),default=None),
        'frequency_khz':{p:distribution([x['frequency_khz'][p] for x in monitor]) for p in (monitor[0]['frequency_khz'] if monitor else [])},
        'observed_alternates':{p:sorted(set(x['usb_alternate_settings'].get('1-1.2.'+p) for x in monitor)) for p in ports},
        'exit':json.loads((directory/'exit.json').read_text()) if (directory/'exit.json').exists() else {'status':'runner_failed_or_incomplete'},
        'counters':read_csv(directory/'counters.csv')}
    (directory/'summary.json').write_text(json.dumps(report,indent=2));reports.append(report)
(root/'summaries.json').write_text(json.dumps(reports,indent=2))
print(json.dumps([{'run':r['run'],'formal_s':r['formal_duration_s'],'fps':[round(x['fps'],3) for x in r['ports'].values()],
    'MB_s':round(r['total_MB_s'],3),'resource_samples':r['resource_samples']} for r in reports]))
